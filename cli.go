package main

import (
	"crypto/sha256"
	"encoding/hex"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"
)

const (
	pluginName    = "robot"
	pluginVersion = "0.1.0"
	pluginRuntime = "c"
)

var (
	buildTargets = []string{
		"darwin/arm64",
		"linux/amd64",
		"linux/arm64",
		"windows/amd64",
	}
	verifierFiles = []string{
		"cli_test.go",
		"selftest.go",
	}
)

const usageText = `usage: dialtone robot <command> [flags]

Minimal pure-C robot deployer and controller plugin for Dialtone metal.
Zero legacy daemons, zero Python, zero NATS, zero OpenCV. Embeds 18KB robot-jetson + 67KB robot-revpi.

Robot and plugin commands (work anywhere after install, zero Go toolchain required):
  deploy --jetson <node> --revpi <addr> [flags]
                           Deploy embedded C binaries to Jetson + RevPi over metal
  status [--port 9726 | --jetson <node> | --json]
                           Check live telemetry + camera or print plugin identity JSON
  reset  [--port 9726]     Reset drive faults on local imported gateway
  stop   --jetson <node> [--revpi <addr>]
                           Disable robot and stop remote C daemons
  cmd    --port 9726 --op <enable|disable|move|limits|estop|clear_estop|reset|home_hm35>
                           Send native JSON control command to robot gateway
  test [--json] [--offline] [--runs N] [--api <url>]
                           Run Mode B hermetic self-test (dialtone.plugin.test.v1)
  doctor [--json] [--api <url>]
                           Diagnose host OS/arch, daemon verification, and env isolation
  auth <status|help>       Provider-neutral non-secret auth status (exit 0/1/2)
  version                  Print plugin version and embedded C binary digests
  help                     Show this help

Repo dev and packaging commands (run inside repo via ./robot.sh):
  install                  Download Go module dependencies
  lint                     Run gofmt check and go vet
  format                   Format Go sources in place
  build [--all] [--out <dir>]
                           Compile CGO_ENABLED=0 binaries + .sha256 checksums into dist/
  deploy --local           Build host binary and run dialtone plugin install robot --file
  share                    Run dialtone plugin share robot
  test [--repo] [--list] [--filter <re>]
                           Run Mode A Go tests (records logs/<id>.{json,log})
  clean                    Remove dist/ build artifacts (retains logs/)
`

func Run(args []string, stdout, stderr io.Writer) int {
	if len(args) == 0 || isHelpArg(args[0]) {
		_, _ = fmt.Fprint(stdout, usageText)
		return 0
	}

	switch args[0] {
	case "deploy":
		return cmdDeploy(args[1:], stdout, stderr)
	case "status":
		return cmdStatus(args[1:], stdout, stderr)
	case "reset":
		return cmdReset(args[1:], stdout, stderr)
	case "stop":
		return cmdStop(args[1:], stdout, stderr)
	case "cmd":
		return cmdControl(args[1:], stdout, stderr)
	case "version", "-v", "--version", "-V":
		return cmdVersion(stdout)
	case "auth":
		return runAuth(args[1:], stdout, stderr)
	case "doctor":
		return runDoctor(args[1:], stdout, stderr)
	case "test":
		return dispatchTest(args[1:], stdout, stderr)
	case "install":
		return runRepoInstall(stdout, stderr)
	case "lint":
		return runRepoLint(stdout, stderr)
	case "format":
		return runRepoFormat(stdout, stderr)
	case "build":
		return runRepoBuild(args[1:], stdout, stderr)
	case "share":
		return runRepoShare(stdout, stderr)
	case "clean":
		return runRepoClean(stdout, stderr)
	default:
		_, _ = fmt.Fprintf(stderr, "dialtone %s: unknown command %q\n\n%s", pluginName, args[0], usageText)
		return 2
	}
}

func dispatchTest(args []string, stdout, stderr io.Writer) int {
	if os.Getenv("DIALTONE_PLUGIN_NAME") != "" {
		return runSelfTest(args, stdout, stderr)
	}
	wantRepo, wantSelf := false, false
	for _, a := range args {
		switch a {
		case "--repo", "--list", "--filter":
			wantRepo = true
		case "--self", "--offline", "--api", "--runs", "--json":
			wantSelf = true
		}
		if strings.HasPrefix(a, "--filter=") {
			wantRepo = true
		}
		if strings.HasPrefix(a, "--api=") || strings.HasPrefix(a, "--runs=") {
			wantSelf = true
		}
	}
	if wantSelf && !wantRepo {
		return runSelfTest(args, stdout, stderr)
	}
	if wantRepo {
		return runRepoTests(args, stdout, stderr)
	}
	if _, err := findRepoRoot(); err == nil {
		return runRepoTests(args, stdout, stderr)
	}
	return runSelfTest(args, stdout, stderr)
}

func findRepoRoot() (string, error) {
	dir, err := os.Getwd()
	if err != nil {
		return "", err
	}
	for {
		if _, err := os.Stat(filepath.Join(dir, "go.mod")); err == nil {
			if _, err := os.Stat(filepath.Join(dir, "cli.go")); err == nil {
				return dir, nil
			}
		}
		parent := filepath.Dir(dir)
		if parent == dir {
			return "", fmt.Errorf("not inside a dialtone plugin repository (missing go.mod and cli.go)")
		}
		dir = parent
	}
}

func runRepoInstall(stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	cmd := exec.Command("go", "mod", "download")
	cmd.Dir = root
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	if err := cmd.Run(); err != nil {
		_, _ = fmt.Fprintf(stderr, "install failed: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprintln(stdout, "dependencies ready")
	return 0
}

func runRepoFormat(stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	cmd := exec.Command("gofmt", "-w", ".")
	cmd.Dir = root
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	if err := cmd.Run(); err != nil {
		_, _ = fmt.Fprintf(stderr, "format failed: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprintln(stdout, "formatted sources")
	return 0
}

func runRepoLint(stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	out, err := exec.Command("gofmt", "-l", root).CombinedOutput()
	if err != nil {
		_, _ = fmt.Fprintf(stderr, "gofmt check failed: %v\n%s\n", err, string(out))
		return 1
	}
	if unformatted := strings.TrimSpace(string(out)); unformatted != "" {
		_, _ = fmt.Fprintf(stderr, "unformatted Go files:\n%s\n", unformatted)
		return 1
	}
	vet := exec.Command("go", "vet", "./...")
	vet.Dir = root
	vet.Stdout = stdout
	vet.Stderr = stderr
	if err := vet.Run(); err != nil {
		_, _ = fmt.Fprintf(stderr, "go vet failed: %v\n", err)
		return 1
	}
	if cc, ccArgs, ok := findCCompiler(); ok {
		args := append(append([]string{}, ccArgs...), "-fsyntax-only", "-Wall", "-Wextra", filepath.Join("c", "robot_test.c"))
		cchk := exec.Command(cc, args...)
		cchk.Dir = root
		cchk.Stdout = stdout
		cchk.Stderr = stderr
		if err := cchk.Run(); err != nil {
			_, _ = fmt.Fprintf(stderr, "C lint (%s c/robot_test.c) failed: %v\n", cc, err)
			return 1
		}
	}
	_, _ = fmt.Fprintln(stdout, "lint passed")
	return 0
}

func findCCompiler() (string, []string, bool) {
	for _, cand := range []string{"cc", "clang", "gcc"} {
		if p, err := exec.LookPath(cand); err == nil {
			return p, nil, true
		}
	}
	if zig, err := exec.LookPath("zig"); err == nil {
		return zig, []string{"cc"}, true
	}
	return "", nil, false
}

func runRepoBuild(args []string, stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	buildAll := false
	outDir := filepath.Join(root, "dist")
	for i := 0; i < len(args); i++ {
		switch args[i] {
		case "--all":
			buildAll = true
		case "--out":
			if i+1 >= len(args) {
				_, _ = fmt.Fprintln(stderr, "--out requires a directory")
				return 2
			}
			i++
			outDir = args[i]
		default:
			_, _ = fmt.Fprintf(stderr, "unknown build flag %q\n", args[i])
			return 2
		}
	}

	targets := []string{runtime.GOOS + "/" + runtime.GOARCH}
	if buildAll {
		targets = buildTargets
	}
	if err := os.MkdirAll(outDir, 0o755); err != nil {
		_, _ = fmt.Fprintf(stderr, "mkdir %s: %v\n", outDir, err)
		return 1
	}

	for _, t := range targets {
		parts := strings.Split(t, "/")
		if len(parts) != 2 {
			_, _ = fmt.Fprintf(stderr, "invalid target %q\n", t)
			return 1
		}
		goos, goarch := parts[0], parts[1]
		ext := ""
		if goos == "windows" {
			ext = ".exe"
		}
		binName := fmt.Sprintf("dialtone-%s-%s-%s%s", pluginName, goos, goarch, ext)
		binPath := filepath.Join(outDir, binName)
		cmd := exec.Command("go", "build", "-trimpath", "-ldflags=-s -w", "-o", binPath, ".")
		cmd.Dir = root
		cmd.Env = append(os.Environ(), "CGO_ENABLED=0", "GOOS="+goos, "GOARCH="+goarch)
		cmd.Stdout = stdout
		cmd.Stderr = stderr
		if err := cmd.Run(); err != nil {
			_, _ = fmt.Fprintf(stderr, "build %s failed: %v\n", t, err)
			return 1
		}
		sum, err := sha256File(binPath)
		if err != nil {
			_, _ = fmt.Fprintf(stderr, "checksum %s: %v\n", binName, err)
			return 1
		}
		if err := os.WriteFile(binPath+".sha256", []byte(fmt.Sprintf("%s  %s\n", sum, binName)), 0o644); err != nil {
			_, _ = fmt.Fprintf(stderr, "write sha256: %v\n", err)
			return 1
		}
		_, _ = fmt.Fprintf(stdout, "built %s (sha256:%s)\n", binName, sum)
	}
	return 0
}

func runRepoDeploy(args []string, stdout, stderr io.Writer) int {
	if len(args) != 1 || args[0] != "--local" {
		_, _ = fmt.Fprintln(stderr, "usage: deploy --local")
		return 2
	}
	if code := runRepoBuild(nil, stdout, stderr); code != 0 {
		return code
	}
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	ext := ""
	if runtime.GOOS == "windows" {
		ext = ".exe"
	}
	binPath := filepath.Join(root, "dist", fmt.Sprintf("dialtone-%s-%s-%s%s", pluginName, runtime.GOOS, runtime.GOARCH, ext))
	cmd := exec.Command(dialtoneBin(), "plugin", "install", pluginName, "--file", binPath)
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	if err := cmd.Run(); err != nil {
		_, _ = fmt.Fprintf(stderr, "dialtone plugin install %s failed: %v\n", pluginName, err)
		return 1
	}
	return 0
}

func runRepoShare(stdout, stderr io.Writer) int {
	cmd := exec.Command(dialtoneBin(), "plugin", "share", pluginName)
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	if err := cmd.Run(); err != nil {
		_, _ = fmt.Fprintf(stderr, "dialtone plugin share %s failed: %v\n", pluginName, err)
		return 1
	}
	return 0
}

func runRepoClean(stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}
	if err := os.RemoveAll(filepath.Join(root, "dist")); err != nil {
		_, _ = fmt.Fprintf(stderr, "clean dist: %v\n", err)
		return 1
	}
	_, _ = fmt.Fprintln(stdout, "removed dist/ (logs/ retained)")
	return 0
}

func sha256File(path string) (string, error) {
	f, err := os.Open(path)
	if err != nil {
		return "", err
	}
	defer f.Close()
	h := sha256.New()
	if _, err := io.Copy(h, f); err != nil {
		return "", err
	}
	return hex.EncodeToString(h.Sum(nil)), nil
}
