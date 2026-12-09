package main

import (
	"bytes"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"
	"testing"
)

func TestHelpAndVersion(t *testing.T) {
	var out, errBuf bytes.Buffer
	if code := Run([]string{"help"}, &out, &errBuf); code != 0 {
		t.Fatalf("help exit=%d stderr=%s", code, errBuf.String())
	}
	if !strings.Contains(out.String(), "dialtone robot") {
		t.Fatalf("unexpected help output: %s", out.String())
	}
	if strings.Contains(out.String(), "\u2014") {
		t.Fatalf("help output must not contain em-dash characters")
	}

	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"version"}, &out, &errBuf); code != 0 {
		t.Fatalf("version exit=%d stderr=%s", code, errBuf.String())
	}
	if !strings.Contains(out.String(), "dialtone-robot "+pluginVersion) ||
		!strings.Contains(out.String(), "robot-jetson") ||
		!strings.Contains(out.String(), "robot-revpi") {
		t.Fatalf("unexpected version output: %q", out.String())
	}
}

func TestAuthContract(t *testing.T) {
	var out, errBuf bytes.Buffer
	code := Run([]string{"auth", "status", "--json"}, &out, &errBuf)
	if code != 1 {
		t.Fatalf("stock auth status expected exit 1, got %d", code)
	}
	var rep authStatusReport
	if err := json.Unmarshal(out.Bytes(), &rep); err != nil {
		t.Fatalf("invalid auth json: %v", err)
	}
	if rep.Status != "not_configured" || rep.Configured || rep.Verified {
		t.Fatalf("unexpected stock auth report: %+v", rep)
	}

	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"auth", "bogus"}, &out, &errBuf); code != 2 {
		t.Fatalf("invalid auth subcommand expected exit 2, got %d", code)
	}
}

func TestSelfTestAndDoctor(t *testing.T) {
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_ = json.NewEncoder(w).Encode(map[string]any{
			"plugins": []map[string]any{
				{
					"verified": true,
					"manifest": map[string]any{
						"name":        pluginName,
						"blob_digest": "sha256:1111111111111111111111111111111111111111111111111111111111111111",
					},
				},
			},
		})
	}))
	defer srv.Close()

	var out, errBuf bytes.Buffer
	code := Run([]string{"test", "--self", "--json", "--api", srv.URL, "--runs", "2"}, &out, &errBuf)
	if code != 0 {
		t.Fatalf("self test exit=%d stdout=%s stderr=%s", code, out.String(), errBuf.String())
	}
	var rep pluginTestReport
	if err := json.Unmarshal(out.Bytes(), &rep); err != nil {
		t.Fatalf("decode self-test json: %v", err)
	}
	if !rep.OK || rep.Schema != "dialtone.plugin.test.v1" || rep.Plugin != "robot" || rep.Summary.Pass != 4 || rep.Summary.Fail != 0 {
		t.Fatalf("unexpected self-test report: %+v", rep)
	}
	if rep.Digest == "" {
		t.Fatalf("expected digest from manifest.blob_digest, got empty")
	}
	if rep.Metrics == nil || rep.Metrics.Runs != 2 {
		t.Fatalf("expected timing metrics for 2 runs, got: %+v", rep.Metrics)
	}

	// Offline skips daemon check and exits 0.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"test", "--self", "--offline", "--json"}, &out, &errBuf); code != 0 {
		t.Fatalf("offline self-test exit=%d stdout=%s", code, out.String())
	}

	// Missing daemon precondition returns exit 3.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"test", "--self", "--json", "--api", "http://127.0.0.1:1"}, &out, &errBuf); code != 3 {
		t.Fatalf("unreachable daemon expected exit 3, got %d", code)
	}

	// Doctor succeeds against mock daemon.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"doctor", "--json", "--api", srv.URL}, &out, &errBuf); code != 0 {
		t.Fatalf("doctor exit=%d stdout=%s stderr=%s", code, out.String(), errBuf.String())
	}
}

func TestRobotCommandsPreserved(t *testing.T) {
	// Deploy without --local routes to Jetson/RevPi robot deploy (requires --jetson).
	var out, errBuf bytes.Buffer
	if code := Run([]string{"deploy"}, &out, &errBuf); code != 2 {
		t.Fatalf("deploy without args expected exit 2, got %d", code)
	}
	if !strings.Contains(errBuf.String(), "--jetson") {
		t.Fatalf("expected --jetson error, got stderr=%q", errBuf.String())
	}

	// Stop without --jetson returns exit 2.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"stop"}, &out, &errBuf); code != 2 {
		t.Fatalf("stop without --jetson expected exit 2, got %d", code)
	}

	// Cmd without --op returns exit 2.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"cmd"}, &out, &errBuf); code != 2 {
		t.Fatalf("cmd without --op expected exit 2, got %d", code)
	}

	// Status --json returns plugin identity without hitting a live robot gateway.
	out.Reset()
	errBuf.Reset()
	if code := Run([]string{"status", "--json"}, &out, &errBuf); code != 0 {
		t.Fatalf("status --json exit=%d stderr=%s", code, errBuf.String())
	}
	var st map[string]any
	if err := json.Unmarshal(out.Bytes(), &st); err != nil {
		t.Fatalf("invalid status --json: %v", err)
	}
	if st["plugin"] != "robot" || st["runtime"] != "c" {
		t.Fatalf("unexpected plugin status json: %+v", st)
	}
}

func TestCompiledBinarySmoke(t *testing.T) {
	root, err := findRepoRoot()
	if err != nil {
		t.Fatalf("findRepoRoot: %v", err)
	}
	binPath := filepath.Join(t.TempDir(), "dialtone-robot")
	build := exec.Command("go", "build", "-o", binPath, ".")
	build.Dir = root
	if out, err := build.CombinedOutput(); err != nil {
		t.Fatalf("go build failed: %v\n%s", err, string(out))
	}
	smoke := exec.Command(binPath, "test", "--offline", "--json")
	smoke.Env = append(os.Environ(), "DIALTONE_PLUGIN_NAME=robot")
	smokeOut, err := smoke.CombinedOutput()
	if err != nil {
		t.Fatalf("compiled binary Mode B test failed: %v\n%s", err, string(smokeOut))
	}
	var smokeRep pluginTestReport
	if err := json.Unmarshal(smokeOut, &smokeRep); err != nil {
		t.Fatalf("decode smoke json: %v\n%s", err, string(smokeOut))
	}
	if !smokeRep.OK || smokeRep.Plugin != "robot" || smokeRep.Summary.Pass != 3 || smokeRep.Summary.Skip != 1 {
		t.Fatalf("unexpected smoke report: %+v", smokeRep)
	}
}

func TestCRuntimeUnitTests(t *testing.T) {
	root, err := findRepoRoot()
	if err != nil {
		t.Fatalf("findRepoRoot: %v", err)
	}
	cc, ccArgs, ok := findCCompiler()
	if !ok {
		t.Skip("no C compiler (cc/clang/gcc/zig) installed on host")
	}
	outBin := filepath.Join(t.TempDir(), "robot_test")
	args := append(append([]string{}, ccArgs...), "-O2", "-Wall", "-Wextra", filepath.Join("c", "robot_test.c"), "-lm", "-o", outBin)
	compile := exec.Command(cc, args...)
	compile.Dir = root
	if out, err := compile.CombinedOutput(); err != nil {
		t.Fatalf("compile c/robot_test.c with %s failed: %v\n%s", cc, err, string(out))
	}
	run := exec.Command(outBin)
	out, err := run.CombinedOutput()
	if err != nil {
		t.Fatalf("c/robot_test.c execution failed: %v\n%s", err, string(out))
	}
	if !strings.Contains(string(out), "PASS: robot_test.c") {
		t.Fatalf("unexpected C unit test output: %s", string(out))
	}
}

func TestCJetsonSyntaxCheck(t *testing.T) {
	if runtime.GOOS != "linux" {
		t.Skip("Linux V4L2 header <linux/videodev2.h> required to syntax-check c/robot_jetson.c")
	}
	root, err := findRepoRoot()
	if err != nil {
		t.Fatalf("findRepoRoot: %v", err)
	}
	cc, ccArgs, ok := findCCompiler()
	if !ok {
		t.Skip("no C compiler installed on host")
	}
	args := append(append([]string{}, ccArgs...), "-fsyntax-only", "-Wall", "-Wextra", filepath.Join("c", "robot_jetson.c"))
	cmd := exec.Command(cc, args...)
	cmd.Dir = root
	if out, err := cmd.CombinedOutput(); err != nil {
		t.Fatalf("%s syntax check on c/robot_jetson.c failed: %v\n%s", cc, err, string(out))
	}
}
