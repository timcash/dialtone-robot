package main

import (
	"archive/tar"
	"bytes"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"os"
	"runtime"
	"sort"
	"strconv"
	"strings"
	"time"
)

type pluginTestCheck struct {
	ID         string `json:"id"`
	Name       string `json:"name"`
	Status     string `json:"status"`
	DurationMS int64  `json:"duration_ms"`
	Detail     string `json:"detail"`
	Error      string `json:"error,omitempty"`
}

type pluginTestSummary struct {
	Pass int `json:"pass"`
	Fail int `json:"fail"`
	Skip int `json:"skip"`
}

type pluginTestMetrics struct {
	P50MS float64 `json:"p50_ms,omitempty"`
	P95MS float64 `json:"p95_ms,omitempty"`
	Runs  int     `json:"runs,omitempty"`
}

type pluginTestReport struct {
	Schema     string             `json:"schema"`
	Plugin     string             `json:"plugin"`
	Version    string             `json:"version"`
	Digest     string             `json:"digest,omitempty"`
	Node       string             `json:"node"`
	OS         string             `json:"os"`
	Arch       string             `json:"arch"`
	OK         bool               `json:"ok"`
	DurationMS int64              `json:"duration_ms"`
	Summary    pluginTestSummary  `json:"summary"`
	Metrics    *pluginTestMetrics `json:"metrics,omitempty"`
	Checks     []pluginTestCheck  `json:"checks"`
}

func runSelfTest(args []string, stdout, stderr io.Writer) int {
	wantJSON := false
	offline := false
	apiURL := os.Getenv("DIALTONE_API")
	if apiURL == "" {
		apiURL = "http://127.0.0.1:8788"
	}
	runs := 1

	for i := 0; i < len(args); i++ {
		switch args[i] {
		case "--self":
			continue
		case "--json":
			wantJSON = true
		case "--offline":
			offline = true
		case "--api":
			if i+1 >= len(args) {
				_, _ = fmt.Fprintln(stderr, "--api requires a URL")
				return 2
			}
			i++
			apiURL = args[i]
		case "--runs":
			if i+1 >= len(args) {
				_, _ = fmt.Fprintln(stderr, "--runs requires a positive integer")
				return 2
			}
			i++
			n, err := strconv.Atoi(args[i])
			if err != nil || n < 1 || n > 100 {
				_, _ = fmt.Fprintf(stderr, "invalid --runs value %q (must be 1..100)\n", args[i])
				return 2
			}
			runs = n
		default:
			if strings.HasPrefix(args[i], "--api=") {
				apiURL = strings.TrimPrefix(args[i], "--api=")
				continue
			}
			if strings.HasPrefix(args[i], "--runs=") {
				n, err := strconv.Atoi(strings.TrimPrefix(args[i], "--runs="))
				if err != nil || n < 1 || n > 100 {
					_, _ = fmt.Fprintf(stderr, "invalid --runs value %q\n", args[i])
					return 2
				}
				runs = n
				continue
			}
			_, _ = fmt.Fprintf(stderr, "unknown test flag %q\n", args[i])
			return 2
		}
	}

	started := time.Now()
	node := os.Getenv("DIALTONE_NODE")
	if node == "" {
		node, _ = os.Hostname()
	}

	report := pluginTestReport{
		Schema:  "dialtone.plugin.test.v1",
		Plugin:  pluginName,
		Version: pluginVersion,
		Node:    node,
		OS:      runtime.GOOS,
		Arch:    runtime.GOARCH,
		Checks:  make([]pluginTestCheck, 0, 4),
	}

	// 01: Env isolation & zero leaked secrets
	t0 := time.Now()
	leaked := leakedSecretEnvVars(os.Environ())
	pName := os.Getenv("DIALTONE_PLUGIN_NAME")
	if pName == "" {
		pName = "standalone"
	}
	if len(leaked) > 0 {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "01-env-isolation",
			Name:       "Plugin env and zero leaked secrets",
			Status:     "fail",
			DurationMS: time.Since(t0).Milliseconds(),
			Detail:     fmt.Sprintf("leaked %d secret env var(s)", len(leaked)),
			Error:      "leaked env vars: " + strings.Join(leaked, ", "),
		})
	} else {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "01-env-isolation",
			Name:       "Plugin env and zero leaked secrets",
			Status:     "pass",
			DurationMS: time.Since(t0).Milliseconds(),
			Detail:     fmt.Sprintf("plugin=%s, 0 secret env vars leaked", pName),
		})
	}

	// 02: Loopback /api/plugins verified=true
	preconditionFailed := false
	t1 := time.Now()
	if offline {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "02-daemon-verified",
			Name:       "Loopback /api/plugins verified=true",
			Status:     "skip",
			DurationMS: time.Since(t1).Milliseconds(),
			Detail:     "skipped (--offline)",
		})
	} else {
		verified, dig, detail, err := checkDaemonPluginVerified(apiURL, pluginName)
		if err != nil || !verified {
			preconditionFailed = true
			errMsg := detail
			if err != nil {
				errMsg = err.Error()
			}
			report.Checks = append(report.Checks, pluginTestCheck{
				ID:         "02-daemon-verified",
				Name:       "Loopback /api/plugins verified=true",
				Status:     "fail",
				DurationMS: time.Since(t1).Milliseconds(),
				Detail:     detail,
				Error:      errMsg,
			})
		} else {
			report.Digest = dig
			report.Checks = append(report.Checks, pluginTestCheck{
				ID:         "02-daemon-verified",
				Name:       "Loopback /api/plugins verified=true",
				Status:     "pass",
				DurationMS: time.Since(t1).Milliseconds(),
				Detail:     detail,
			})
		}
	}

	// 03: Provider-neutral auth status contract (must leak zero secrets)
	t2 := time.Now()
	var authOut, authErr bytes.Buffer
	authCode := runAuth([]string{"status", "--json"}, &authOut, &authErr)
	var authParsed authStatusReport
	if err := json.Unmarshal(authOut.Bytes(), &authParsed); err != nil || (authCode != 0 && authCode != 1) {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "03-auth-contract",
			Name:       "Non-secret auth status JSON contract",
			Status:     "fail",
			DurationMS: time.Since(t2).Milliseconds(),
			Detail:     fmt.Sprintf("exit=%d", authCode),
			Error:      "auth status --json failed contract check",
		})
	} else {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "03-auth-contract",
			Name:       "Non-secret auth status JSON contract",
			Status:     "pass",
			DurationMS: time.Since(t2).Milliseconds(),
			Detail:     fmt.Sprintf("status=%s exit=%d", authParsed.Status, authCode),
		})
	}

	// 04: Hermetic domain fixture verifying embedded pure-C robot-jetson & robot-revpi ELF binaries
	t3 := time.Now()
	samplesMS := make([]float64, 0, runs)
	var domainErr error
	var jetsonBytes, revpiBytes int
	for i := 0; i < runs; i++ {
		iterStart := time.Now()
		jb, rb, err := runRobotAssetFixture()
		samplesMS = append(samplesMS, float64(time.Since(iterStart).Microseconds())/1000.0)
		if err != nil {
			domainErr = err
			break
		}
		jetsonBytes, revpiBytes = jb, rb
	}
	if domainErr != nil {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "04-domain-fixture",
			Name:       "Embedded pure-C robot-jetson and robot-revpi ELF binaries",
			Status:     "fail",
			DurationMS: time.Since(t3).Milliseconds(),
			Detail:     "embedded ELF verification failed",
			Error:      domainErr.Error(),
		})
	} else {
		report.Checks = append(report.Checks, pluginTestCheck{
			ID:         "04-domain-fixture",
			Name:       "Embedded pure-C robot-jetson and robot-revpi ELF binaries",
			Status:     "pass",
			DurationMS: time.Since(t3).Milliseconds(),
			Detail:     fmt.Sprintf("robot-jetson=%dB robot-revpi=%dB ELF magic verified (%d run(s))", jetsonBytes, revpiBytes, runs),
		})
		p50, p95 := percentiles(samplesMS)
		report.Metrics = &pluginTestMetrics{
			P50MS: p50,
			P95MS: p95,
			Runs:  len(samplesMS),
		}
	}

	for _, c := range report.Checks {
		switch c.Status {
		case "pass":
			report.Summary.Pass++
		case "fail":
			report.Summary.Fail++
		case "skip":
			report.Summary.Skip++
		}
	}
	report.OK = report.Summary.Fail == 0
	report.DurationMS = time.Since(started).Milliseconds()

	if wantJSON {
		enc := json.NewEncoder(stdout)
		enc.SetIndent("", "  ")
		_ = enc.Encode(report)
	} else {
		for _, c := range report.Checks {
			_, _ = fmt.Fprintf(stdout, "[%s] %s: %s (%s)\n", strings.ToUpper(c.Status), c.ID, c.Name, c.Detail)
			if c.Error != "" {
				_, _ = fmt.Fprintf(stderr, "  error: %s\n", c.Error)
			}
		}
		_, _ = fmt.Fprintf(stdout, "summary: pass=%d fail=%d skip=%d (%dms)\n",
			report.Summary.Pass, report.Summary.Fail, report.Summary.Skip, report.DurationMS)
	}

	if report.OK {
		return 0
	}
	if preconditionFailed && report.Summary.Fail == 1 {
		return 3
	}
	return 1
}

var elfMagic = []byte{0x7f, 'E', 'L', 'F'}

func verifyELFBytes(label string, data []byte) error {
	if len(data) < len(elfMagic) {
		return fmt.Errorf("%s is empty or truncated (%d bytes)", label, len(data))
	}
	if !bytes.HasPrefix(data, elfMagic) {
		return fmt.Errorf("%s missing ELF magic header (got %x)", label, data[:4])
	}
	return nil
}

func runRobotAssetFixture() (int, int, error) {
	jb, err := embeddedAssets.ReadFile("assets/robot-jetson-linux-arm64")
	if err != nil {
		return 0, 0, fmt.Errorf("read embedded robot-jetson: %w", err)
	}
	if err := verifyELFBytes("robot-jetson", jb); err != nil {
		return 0, 0, err
	}

	rb, err := embeddedAssets.ReadFile("assets/robot-revpi-linux-arm64")
	if err != nil {
		return 0, 0, fmt.Errorf("read embedded robot-revpi: %w", err)
	}
	if err := verifyELFBytes("robot-revpi", rb); err != nil {
		return 0, 0, err
	}

	tarPath, err := buildEmbeddedTar()
	if err != nil {
		return 0, 0, fmt.Errorf("buildEmbeddedTar: %w", err)
	}
	defer os.Remove(tarPath)

	f, err := os.Open(tarPath)
	if err != nil {
		return 0, 0, fmt.Errorf("open tar bundle: %w", err)
	}
	defer f.Close()

	tr := tar.NewReader(f)
	seen := map[string]int{}
	for {
		h, err := tr.Next()
		if err == io.EOF {
			break
		}
		if err != nil {
			return 0, 0, fmt.Errorf("read tar bundle: %w", err)
		}
		hdr := make([]byte, 4)
		if _, err := io.ReadFull(tr, hdr); err != nil {
			return 0, 0, fmt.Errorf("read tar entry %s header: %w", h.Name, err)
		}
		if err := verifyELFBytes("tar:"+h.Name, hdr); err != nil {
			return 0, 0, err
		}
		seen[h.Name] = int(h.Size)
	}
	if seen["robot-jetson"] != len(jb) || seen["robot-revpi"] != len(rb) {
		return 0, 0, fmt.Errorf("tar bundle mismatch: got %+v expected jetson=%d revpi=%d", seen, len(jb), len(rb))
	}
	return len(jb), len(rb), nil
}

func leakedSecretEnvVars(environ []string) []string {
	var leaked []string
	for _, entry := range environ {
		k, v, ok := strings.Cut(entry, "=")
		if !ok || strings.TrimSpace(v) == "" {
			continue
		}
		up := strings.ToUpper(k)
		if up == "DIALTONE_SECRET" ||
			up == "DIALTONE_SECRET_KEY" ||
			up == "DIALTONE_GATEWAY_TOKEN" ||
			up == "MESH_ORIGIN_TOKEN" ||
			strings.HasPrefix(up, "DIALTONE_SECRET_") {
			leaked = append(leaked, k)
		}
	}
	sort.Strings(leaked)
	return leaked
}

func checkDaemonPluginVerified(apiURL, name string) (bool, string, string, error) {
	client := &http.Client{Timeout: 3 * time.Second}
	resp, err := client.Get(strings.TrimRight(apiURL, "/") + "/api/plugins")
	if err != nil {
		return false, "", "local dialtone daemon unreachable", err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return false, "", fmt.Sprintf("HTTP %d from /api/plugins", resp.StatusCode), fmt.Errorf("unexpected status %d", resp.StatusCode)
	}
	var payload struct {
		Plugins []struct {
			Name       string `json:"name"`
			Verified   bool   `json:"verified"`
			BlobDigest string `json:"blob_digest"`
			Digest     string `json:"digest"`
			Manifest   struct {
				Name       string `json:"name"`
				BlobDigest string `json:"blob_digest"`
			} `json:"manifest"`
		} `json:"plugins"`
	}
	if err := json.NewDecoder(resp.Body).Decode(&payload); err != nil {
		return false, "", "invalid JSON from /api/plugins", err
	}
	for _, p := range payload.Plugins {
		pName := p.Name
		if pName == "" {
			pName = p.Manifest.Name
		}
		if pName == name {
			dig := p.BlobDigest
			if dig == "" {
				dig = p.Manifest.BlobDigest
			}
			if dig == "" {
				dig = p.Digest
			}
			if p.Verified {
				return true, dig, fmt.Sprintf("verified=true digest=%s", dig), nil
			}
			return false, dig, "plugin installed but verified=false", fmt.Errorf("plugin %s not verified", name)
		}
	}
	return false, "", fmt.Sprintf("plugin %q not listed in /api/plugins", name), fmt.Errorf("plugin %s not installed", name)
}

func percentiles(samples []float64) (float64, float64) {
	if len(samples) == 0 {
		return 0, 0
	}
	cp := append([]float64(nil), samples...)
	sort.Float64s(cp)
	p50 := cp[(len(cp)-1)*50/100]
	p95 := cp[(len(cp)-1)*95/100]
	return round3(p50), round3(p95)
}

func round3(v float64) float64 {
	return float64(int64(v*1000+0.5)) / 1000.0
}
