package main

import (
	"archive/tar"
	"bytes"
	"crypto/sha256"
	"embed"
	"encoding/base64"
	"encoding/hex"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"io"
	"net/http"
	"os"
	"os/exec"
	"path/filepath"
	"regexp"
	"runtime"
	"strconv"
	"strings"
	"time"
)

//go:embed assets/robot-jetson-linux-arm64 assets/robot-revpi-linux-arm64
var embeddedAssets embed.FS

type blobShareResult struct {
	Blake3Hash string `json:"blake3_hash"`
	TicketURI  string `json:"ticket_uri"`
	Bytes      int64  `json:"bytes"`
}

func dialtoneBin() string {
	if p := os.Getenv("DIALTONE_BIN"); p != "" {
		return p
	}
	home, _ := os.UserHomeDir()
	name := "dialtone"
	if runtime.GOOS == "windows" {
		name = "dialtone.exe"
	}
	if home != "" {
		cand := filepath.Join(home, ".dialtone", "bin", name)
		if _, err := os.Stat(cand); err == nil {
			return cand
		}
	}
	return name
}

func runLocal(timeout time.Duration, name string, args ...string) (string, error) {
	cmd := exec.Command(name, args...)
	var out bytes.Buffer
	cmd.Stdout = &out
	cmd.Stderr = &out
	if err := cmd.Start(); err != nil {
		return "", err
	}
	done := make(chan error, 1)
	go func() { done <- cmd.Wait() }()
	select {
	case err := <-done:
		return out.String(), err
	case <-time.After(timeout):
		_ = cmd.Process.Kill()
		return out.String(), fmt.Errorf("command timed out after %s: %s %s", timeout, name, strings.Join(args, " "))
	}
}

func extractJSONObject(raw string) ([]byte, error) {
	start := strings.IndexByte(raw, '{')
	end := strings.LastIndexByte(raw, '}')
	if start < 0 || end < start {
		return nil, fmt.Errorf("no JSON object in output: %s", strings.TrimSpace(raw))
	}
	return []byte(raw[start : end+1]), nil
}

func shareBlobFile(path string) (blobShareResult, error) {
	out, err := runLocal(20*time.Second, dialtoneBin(), "blob", "share", path)
	if err != nil {
		return blobShareResult{}, fmt.Errorf("dialtone blob share failed: %w (%s)", err, strings.TrimSpace(out))
	}
	js, err := extractJSONObject(out)
	if err != nil {
		return blobShareResult{}, err
	}
	var res blobShareResult
	if err := json.Unmarshal(js, &res); err != nil {
		return blobShareResult{}, fmt.Errorf("parse blob share json: %w", err)
	}
	if res.TicketURI == "" || res.Blake3Hash == "" {
		return blobShareResult{}, fmt.Errorf("incomplete blob share response: %s", string(js))
	}
	return res, nil
}

func execMetalBash(node string, script string, timeout time.Duration) (string, error) {
	b64 := base64.StdEncoding.EncodeToString([]byte(script))
	remoteCmd := fmt.Sprintf("echo %s | base64 -d | bash", b64)
	out, err := runLocal(timeout, dialtoneBin(), "exec", "--node", node, "--bash", "--", remoteCmd)
	return out, err
}

func buildEmbeddedTar() (string, error) {
	jetsonBin, err := embeddedAssets.ReadFile("assets/robot-jetson-linux-arm64")
	if err != nil {
		return "", fmt.Errorf("read embedded robot-jetson: %w", err)
	}
	revpiBin, err := embeddedAssets.ReadFile("assets/robot-revpi-linux-arm64")
	if err != nil {
		return "", fmt.Errorf("read embedded robot-revpi: %w", err)
	}

	tmp, err := os.CreateTemp("", "dialtone-robot-bundle-*.tar")
	if err != nil {
		return "", err
	}
	tw := tar.NewWriter(tmp)
	entries := []struct {
		name string
		data []byte
	}{
		{"robot-jetson", jetsonBin},
		{"robot-revpi", revpiBin},
	}
	for _, e := range entries {
		hdr := &tar.Header{
			Name:    e.name,
			Mode:    0o755,
			Size:    int64(len(e.data)),
			ModTime: time.Now(),
		}
		if err := tw.WriteHeader(hdr); err != nil {
			_ = tmp.Close()
			_ = os.Remove(tmp.Name())
			return "", err
		}
		if _, err := tw.Write(e.data); err != nil {
			_ = tmp.Close()
			_ = os.Remove(tmp.Name())
			return "", err
		}
	}
	if err := tw.Close(); err != nil {
		_ = tmp.Close()
		_ = os.Remove(tmp.Name())
		return "", err
	}
	if err := tmp.Close(); err != nil {
		_ = os.Remove(tmp.Name())
		return "", err
	}
	return tmp.Name(), nil
}

func sha256Hex(b []byte) string {
	s := sha256.Sum256(b)
	return hex.EncodeToString(s[:])
}

func shellQuote(s string) string {
	return "'" + strings.ReplaceAll(s, "'", "'\"'\"'") + "'"
}

func formatScpHost(host string) string {
	if strings.Contains(host, ":") && !strings.HasPrefix(host, "[") {
		return "[" + host + "]"
	}
	return host
}

func formatURLHost(host string) string {
	if strings.Contains(host, ":") && !strings.HasPrefix(host, "[") {
		// Escape IPv6 scope '%' as %25 for curl/URL
		return "[" + strings.ReplaceAll(host, "%", "%25") + "]"
	}
	return host
}

var validNodeRe = regexp.MustCompile(`^[a-zA-Z0-9._-]+$`)

func cmdDeploy(args []string, stdout, stderr io.Writer) int {
	for _, a := range args {
		if a == "--local" {
			return runRepoDeploy(args, stdout, stderr)
		}
	}

	fs := flag.NewFlagSet("deploy", flag.ContinueOnError)
	fs.SetOutput(stderr)
	jetson := fs.String("jetson", "", "Dialtone metal peer name for Jetson (e.g. jetson-9)")
	revpi := fs.String("revpi", "", "RevPi host reachable from Jetson (IPv4 or IPv6 link-local like fe80::...%enP8p1s0)")
	revpiNode := fs.String("revpi-node", "", "Optional Dialtone metal peer name if RevPi is directly on metal")
	revpiUser := fs.String("revpi-user", "pi", "SSH user on RevPi (used only when RevPi is not directly on metal)")
	axes := fs.Int("axes", 9, "Total EtherCAT AS715N axes on RevPi (6 or 9)")
	controlAxes := fs.Int("control-axes", 6, "Controllable axes (e.g. 6 to hold J7-J9 on a 9-servo bench)")
	robotName := fs.String("robot", "r0005", "Robot profile name (e.g. r0005)")
	videoDev := fs.String("video", "/dev/video0", "V4L2 camera device on Jetson")
	noCamera := fs.Bool("no-camera", false, "Disable V4L2 camera capture on Jetson")
	readOnly := fs.Bool("read-only", false, "Run robot-revpi in strict hardware read-only telemetry mode")
	linkName := fs.String("link-name", "robot-gw", "Dialtone link export name on Jetson")
	localPort := fs.Int("local-port", 0, "Optional local TCP port to import <jetson>/<link-name> onto (e.g. 9726)")
	revpiPort := fs.Int("revpi-port", 9721, "TCP control port on RevPi")
	jetsonPort := fs.Int("jetson-port", 9720, "Local TCP gateway port on Jetson")
	if err := fs.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return 0
		}
		return 2
	}

	if *jetson == "" || !validNodeRe.MatchString(*jetson) {
		_, _ = fmt.Fprintln(stderr, "error: --jetson <metal-peer> is required")
		return 2
	}
	if *revpi == "" && *revpiNode == "" {
		_, _ = fmt.Fprintln(stderr, "error: --revpi <addr> or --revpi-node <metal-peer> is required")
		return 2
	}

	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] packaging embedded C binaries (robot-jetson + robot-revpi)...\n")
	tarPath, err := buildEmbeddedTar()
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "error: %v\n", err)
		return 1
	}
	defer os.Remove(tarPath)

	blob, err := shareBlobFile(tarPath)
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "error: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] shared bundle over metal (%d bytes, blake3=%s...)\n", blob.Bytes, blob.Blake3Hash[:12])

	revpiFlags := fmt.Sprintf("--port %d --axes %d --control-axes %d --bench %s --robot %s",
		*revpiPort, *axes, *controlAxes, shellQuote(*jetson), shellQuote(*robotName))
	if *readOnly {
		revpiFlags += " --read-only"
	}

	// If RevPi itself is a Dialtone metal peer, deploy directly to it over metal!
	if *revpiNode != "" {
		_, _ = fmt.Fprintf(stdout, "[dialtone-robot] deploying robot-revpi directly to metal peer %s...\n", *revpiNode)
		revpiScript := fmt.Sprintf(`set -e
DT="$HOME/.dialtone/bin/dialtone"
"$DT" blob pull %s >/dev/null
mkdir -p "$HOME/.dialtone/robot"
tar -xf "$HOME/.dialtone/blobs/data/%s.data" -C "$HOME/.dialtone/robot" robot-revpi
chmod +x "$HOME/.dialtone/robot/robot-revpi"
sudo pkill -f "revpi_ecat_rt|mhs_revpi_host|robot-revpi" 2>/dev/null || true
sudo systemctl stop rosie-rt-control.service rosie-rt-core.service 2>/dev/null || true
sleep 1
sudo install -m 0755 "$HOME/.dialtone/robot/robot-revpi" /usr/local/bin/robot-revpi
if command -v firewall-cmd >/dev/null 2>&1 && systemctl is-active --quiet firewalld; then
  sudo firewall-cmd --add-port=%d/tcp >/dev/null 2>&1 || true
  sudo firewall-cmd --permanent --add-port=%d/tcp >/dev/null 2>&1 || true
fi
sudo setsid /usr/local/bin/robot-revpi %s > /tmp/robot-revpi.log 2>&1 < /dev/null &
sleep 1.5
curl -sS --max-time 3 http://127.0.0.1:%d/health
`, shellQuote(blob.TicketURI), blob.Blake3Hash, *revpiPort, *revpiPort, revpiFlags, *revpiPort)
		out, err := execMetalBash(*revpiNode, revpiScript, 45*time.Second)
		if err != nil {
			_, _ = fmt.Fprintf(stderr, "error deploying to revpi peer %s: %v\n%s\n", *revpiNode, err, out)
			return 1
		}
		_, _ = fmt.Fprintf(stdout, "[dialtone-robot] revpi %s healthy: %s\n", *revpiNode, strings.TrimSpace(out))
	}

	jetsonCamFlag := fmt.Sprintf("--video %s", shellQuote(*videoDev))
	if *noCamera {
		jetsonCamFlag = "--no-camera"
	}

	revpiHostForJetson := *revpi
	if revpiHostForJetson == "" {
		revpiHostForJetson = "127.0.0.1"
	}

	var revpiPushBlock string
	if *revpiNode == "" && *revpi != "" {
		sshTarget := fmt.Sprintf("%s@%s", *revpiUser, *revpi)
		innerRevpiScript := fmt.Sprintf(`set -e
sudo pkill -f "[r]evpi_ecat_rt|[m]hs_revpi_host|[r]obot-revpi" 2>/dev/null || true
sudo systemctl stop rosie-rt-control.service rosie-rt-core.service 2>/dev/null || true
sudo rm -f /dev/shm/hframe_bench /dev/shm/r0005_arm 2>/dev/null || true
sleep 1
sudo install -m 0755 /tmp/robot-revpi /usr/local/bin/robot-revpi
rm -f /tmp/robot-revpi
if command -v firewall-cmd >/dev/null 2>&1 && systemctl is-active --quiet firewalld; then
  sudo firewall-cmd --add-port=%d/tcp >/dev/null 2>&1 || true
  sudo firewall-cmd --permanent --add-port=%d/tcp >/dev/null 2>&1 || true
fi
sudo setsid /usr/local/bin/robot-revpi %s > /tmp/robot-revpi.log 2>&1 < /dev/null &
sleep 2
curl -sS --max-time 3 http://127.0.0.1:%d/health
`, *revpiPort, *revpiPort, revpiFlags, *revpiPort)
		innerB64 := base64.StdEncoding.EncodeToString([]byte(innerRevpiScript))
		revpiPushBlock = fmt.Sprintf(`
echo "[jetson] pushing 67KB robot-revpi to %s..."
ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=5 %s 'cat > /tmp/robot-revpi' < "$HOME/.dialtone/robot/robot-revpi"
ssh -n -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=5 %s 'echo %s | base64 -d | bash'
echo ""
`, *revpi, shellQuote(sshTarget), shellQuote(sshTarget), innerB64)
	}

	jetsonScript := fmt.Sprintf(`set -e
DT="$HOME/.dialtone/bin/dialtone"
echo "[jetson] pulling dialtone-robot C binaries over metal..."
"$DT" blob pull %s >/dev/null
mkdir -p "$HOME/.dialtone/robot"
tar -xf "$HOME/.dialtone/blobs/data/%s.data" -C "$HOME/.dialtone/robot"
chmod +x "$HOME/.dialtone/robot/robot-jetson" "$HOME/.dialtone/robot/robot-revpi"

echo "[jetson] stopping any legacy NATS/Python/gateway processes and prior robot-jetson..."
pkill -f "[m]hs_fleet_gateway|[m]hs_camera_driver|[m]hs_revpi_dio|[n]ats-server|[r]obot-jetson" 2>/dev/null || true
sleep 1
%s
echo "[jetson] starting standalone 18KB C robot-jetson gateway on 127.0.0.1:%d..."
setsid "$HOME/.dialtone/robot/robot-jetson" --port %d --revpi-host %s --revpi-port %d %s > /tmp/robot-jetson.log 2>&1 < /dev/null &
sleep 1.5

echo "[jetson] exporting %s over Dialtone metal..."
"$DT" link close mhs-gw 2>/dev/null || true
"$DT" link close %s 2>/dev/null || true
"$DT" link export %s --tcp 127.0.0.1:%d >/dev/null
curl -sS --max-time 3 http://127.0.0.1:%d/health
echo "---TELEMETRY---"
curl -sS --max-time 4 http://127.0.0.1:%d/telemetry
`, shellQuote(blob.TicketURI), blob.Blake3Hash, revpiPushBlock,
		*jetsonPort, *jetsonPort, shellQuote(revpiHostForJetson), *revpiPort, jetsonCamFlag,
		*linkName, shellQuote(*linkName), shellQuote(*linkName), *jetsonPort,
		*jetsonPort, *jetsonPort)

	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] deploying to %s (revpi=%s axes=%d ctrl=%d ro=%v)...\n",
		*jetson, revpiHostForJetson, *axes, *controlAxes, *readOnly)
	out, err := execMetalBash(*jetson, jetsonScript, 60*time.Second)
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "error deploying to %s: %v\n%s\n", *jetson, err, out)
		return 1
	}
	_, _ = fmt.Fprint(stdout, out)

	if *localPort > 0 {
		linkID := fmt.Sprintf("%s/%s", *jetson, *linkName)
		localAddr := fmt.Sprintf("127.0.0.1:%d", *localPort)
		_, _ = fmt.Fprintf(stdout, "[dialtone-robot] importing %s -> %s...\n", linkID, localAddr)
		// Close any existing import currently bound to the same local TCP port (e.g. stale legacy links).
		if listOut, err := runLocal(5*time.Second, dialtoneBin(), "link", "list"); err == nil {
			for _, line := range strings.Split(listOut, "\n") {
				fields := strings.Fields(line)
				if len(fields) >= 4 && fields[0] == "import" && strings.Contains(line, localAddr) {
					_, _ = runLocal(5*time.Second, dialtoneBin(), "link", "close", fields[1])
				}
			}
		}
		_, _ = runLocal(5*time.Second, dialtoneBin(), "link", "close", linkID)
		impOut, err := runLocal(10*time.Second, dialtoneBin(), "link", "import", linkID, "--tcp", localAddr)
		if err != nil {
			_, _ = fmt.Fprintf(stderr, "error importing link %s: %v (%s)\n", linkID, err, strings.TrimSpace(impOut))
			return 1
		}
		time.Sleep(1200 * time.Millisecond)
		if err := verifyLocalGateway(*localPort, !*noCamera, stdout); err != nil {
			_, _ = fmt.Fprintf(stderr, "warning: local verify failed: %v\n", err)
			return 1
		}
	}

	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] DEPLOY COMPLETE (%s -> %s, pure C, zero external deps)\n", *jetson, revpiHostForJetson)
	return 0
}

func verifyLocalGateway(port int, checkCamera bool, stdout io.Writer) error {
	cli := &http.Client{Timeout: 4 * time.Second}
	base := fmt.Sprintf("http://127.0.0.1:%d", port)
	var tel map[string]any
	deadline := time.Now().Add(22 * time.Second)
	for {
		resp, err := cli.Get(base + "/telemetry")
		if err == nil {
			body, _ := io.ReadAll(resp.Body)
			resp.Body.Close()
			if resp.StatusCode == 200 && json.Unmarshal(body, &tel) == nil {
				if ok, _ := tel["ok"].(bool); ok {
					wkc, _ := tel["working_counter"].(float64)
					exp, _ := tel["expected_wkc"].(float64)
					if exp <= 0 || wkc >= exp {
						break
					}
					if time.Now().After(deadline) {
						break
					}
					_, _ = fmt.Fprintf(stdout, "[dialtone-robot] waiting for EtherCAT OP ramp (wkc=%.0f/%.0f)...\n", wkc, exp)
				}
			}
		} else if time.Now().After(deadline) {
			return fmt.Errorf("GET /telemetry: %w", err)
		}
		if time.Now().After(deadline) {
			return fmt.Errorf("GET /telemetry timed out waiting for ok=true")
		}
		time.Sleep(1500 * time.Millisecond)
	}
	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] VERIFIED TELEMETRY: transport=%v host=%v wkc=%v/%v faults=%v op=%v\n",
		tel["transport"], tel["host"], tel["working_counter"], tel["expected_wkc"], tel["fault_count"], tel["all_op_enabled"])

	if checkCamera {
		camDeadline := time.Now().Add(8 * time.Second)
		for {
			cresp, err := cli.Get(base + "/camera")
			if err == nil {
				jpg, _ := io.ReadAll(cresp.Body)
				cresp.Body.Close()
				if cresp.StatusCode == 200 && len(jpg) >= 1024 && jpg[0] == 0xFF && jpg[1] == 0xD8 {
					_, _ = fmt.Fprintf(stdout, "[dialtone-robot] VERIFIED CAMERA: %d bytes JPEG (%s)\n", len(jpg), cresp.Header.Get("X-Robot-Camera-Size"))
					break
				}
			}
			if time.Now().After(camDeadline) {
				return fmt.Errorf("GET /camera did not return a valid JPEG within timeout")
			}
			time.Sleep(600 * time.Millisecond)
		}
	}
	return nil
}

func cmdStatus(args []string, stdout, stderr io.Writer) int {
	fs := flag.NewFlagSet("status", flag.ContinueOnError)
	fs.SetOutput(stderr)
	port := fs.Int("port", 9726, "Local imported gateway port")
	jetson := fs.String("jetson", "", "Optional metal peer to query directly")
	wantJSON := fs.Bool("json", false, "Print plugin identity and runtime state as JSON")
	if err := fs.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return 0
		}
		return 2
	}

	portExplicit := false
	fs.Visit(func(f *flag.Flag) {
		if f.Name == "port" {
			portExplicit = true
		}
	})
	if *wantJSON && *jetson == "" && !portExplicit {
		return runPluginStatus(stdout)
	}

	if *jetson != "" {
		out, err := execMetalBash(*jetson, "curl -sS --max-time 3 http://127.0.0.1:9720/health && curl -sS --max-time 3 http://127.0.0.1:9720/telemetry", 10*time.Second)
		if err != nil {
			_, _ = fmt.Fprintf(stderr, "error: %v\n%s\n", err, out)
			return 1
		}
		_, _ = fmt.Fprint(stdout, out)
		return 0
	}
	if err := verifyLocalGateway(*port, true, stdout); err != nil {
		_, _ = fmt.Fprintf(stderr, "error: %v\n", err)
		return 1
	}
	return 0
}

func postCmd(port int, payload string) (string, error) {
	cli := &http.Client{Timeout: 4 * time.Second}
	resp, err := cli.Post(fmt.Sprintf("http://127.0.0.1:%d/cmd", port), "application/json", strings.NewReader(payload))
	if err != nil {
		return "", err
	}
	defer resp.Body.Close()
	b, _ := io.ReadAll(resp.Body)
	if resp.StatusCode != 200 {
		return string(b), fmt.Errorf("HTTP %d: %s", resp.StatusCode, strings.TrimSpace(string(b)))
	}
	return string(b), nil
}

func cmdReset(args []string, stdout, stderr io.Writer) int {
	fs := flag.NewFlagSet("reset", flag.ContinueOnError)
	fs.SetOutput(stderr)
	port := fs.Int("port", 9726, "Local imported gateway port")
	if err := fs.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return 0
		}
		return 2
	}
	out, err := postCmd(*port, `{"op":"reset"}`)
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "reset failed: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprint(stdout, out)
	return 0
}

func cmdStop(args []string, stdout, stderr io.Writer) int {
	fs := flag.NewFlagSet("stop", flag.ContinueOnError)
	fs.SetOutput(stderr)
	jetson := fs.String("jetson", "", "Jetson metal peer")
	revpi := fs.String("revpi", "", "Optional RevPi host reachable from Jetson")
	revpiUser := fs.String("revpi-user", "pi", "SSH user on RevPi")
	if err := fs.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return 0
		}
		return 2
	}
	if *jetson == "" {
		_, _ = fmt.Fprintln(stderr, "error: --jetson is required")
		return 2
	}
	script := `curl -sS -X POST http://127.0.0.1:9720/cmd -H 'Content-Type: application/json' -d '{"op":"disable"}' >/dev/null 2>&1 || true
pkill -f "[r]obot-jetson" 2>/dev/null || true
`
	if *revpi != "" {
		script += fmt.Sprintf("ssh -n -o BatchMode=yes -o ConnectTimeout=5 %s 'sudo pkill -f \"[r]obot-revpi\" 2>/dev/null || true'\n",
			shellQuote(fmt.Sprintf("%s@%s", *revpiUser, *revpi)))
	}
	out, err := execMetalBash(*jetson, script, 20*time.Second)
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "stop failed: %v\n%s\n", err, out)
		return 1
	}
	_, _ = fmt.Fprintf(stdout, "[dialtone-robot] stopped %s\n", *jetson)
	return 0
}

func cmdControl(args []string, stdout, stderr io.Writer) int {
	fs := flag.NewFlagSet("cmd", flag.ContinueOnError)
	fs.SetOutput(stderr)
	port := fs.Int("port", 9726, "Local imported gateway port")
	op := fs.String("op", "", "Command op: enable|disable|estop|clear_estop|reset|limits|move|home_hm35")
	qStr := fs.String("q", "", "Comma-separated joint angles in radians for op=move")
	velScale := fs.Float64("vel-scale", 0.20, "Velocity scale for op=limits")
	maxVel := fs.Float64("max-vel", 0.20, "Max velocity rad/s for op=limits")
	if err := fs.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return 0
		}
		return 2
	}

	if *op == "" {
		_, _ = fmt.Fprintln(stderr, "error: --op is required")
		return 2
	}
	var payload string
	switch *op {
	case "enable", "disable", "estop", "clear_estop", "reset", "home_hm35":
		payload = fmt.Sprintf(`{"op":%q}`, *op)
	case "limits":
		payload = fmt.Sprintf(`{"op":"limits","vel_scale":%.4f,"max_vel_rad_s":%.4f}`, *velScale, *maxVel)
	case "move":
		parts := strings.Split(*qStr, ",")
		vals := make([]string, 0, len(parts))
		for _, p := range parts {
			p = strings.TrimSpace(p)
			if p == "" {
				continue
			}
			f, err := strconv.ParseFloat(p, 64)
			if err != nil {
				_, _ = fmt.Fprintf(stderr, "invalid angle %q: %v\n", p, err)
				return 2
			}
			vals = append(vals, fmt.Sprintf("%.6f", f))
		}
		if len(vals) == 0 {
			_, _ = fmt.Fprintln(stderr, "error: --q is required for op=move")
			return 2
		}
		payload = fmt.Sprintf(`{"op":"move","q":[%s]}`, strings.Join(vals, ","))
	default:
		_, _ = fmt.Fprintf(stderr, "unknown op %q\n", *op)
		return 2
	}

	out, err := postCmd(*port, payload)
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "cmd failed: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprint(stdout, out)
	return 0
}

func cmdVersion(stdout io.Writer) int {
	jb, _ := embeddedAssets.ReadFile("assets/robot-jetson-linux-arm64")
	rb, _ := embeddedAssets.ReadFile("assets/robot-revpi-linux-arm64")
	_, _ = fmt.Fprintf(stdout, "dialtone-robot %s (%s/%s)\n", pluginVersion, runtime.GOOS, runtime.GOARCH)
	_, _ = fmt.Fprintf(stdout, "  embedded robot-jetson (linux/arm64): %d bytes sha256:%s\n", len(jb), sha256Hex(jb))
	_, _ = fmt.Fprintf(stdout, "  embedded robot-revpi  (linux/arm64): %d bytes sha256:%s\n", len(rb), sha256Hex(rb))
	return 0
}
