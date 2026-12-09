package main

import (
	"bufio"
	"bytes"
	"encoding/json"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"strings"
	"time"
)

type goTestEvent struct {
	Time    string  `json:"Time"`
	Action  string  `json:"Action"`
	Package string  `json:"Package"`
	Test    string  `json:"Test"`
	Elapsed float64 `json:"Elapsed"`
	Output  string  `json:"Output"`
}

type recordedTestCase struct {
	Name       string  `json:"name"`
	Package    string  `json:"package"`
	Status     string  `json:"status"`
	ElapsedSec float64 `json:"elapsed_sec"`
}

type recordedTestRun struct {
	Schema     string             `json:"schema"`
	ID         string             `json:"id"`
	Plugin     string             `json:"plugin"`
	StartedAt  string             `json:"started_at"`
	FinishedAt string             `json:"finished_at"`
	DurationMS int64              `json:"duration_ms"`
	OK         bool               `json:"ok"`
	Pass       int                `json:"pass"`
	Fail       int                `json:"fail"`
	Skip       int                `json:"skip"`
	LogFile    string             `json:"log_file"`
	Cases      []recordedTestCase `json:"cases"`
}

func runRepoTests(args []string, stdout, stderr io.Writer) int {
	root, err := findRepoRoot()
	if err != nil {
		_, _ = fmt.Fprintln(stderr, err)
		return 1
	}

	listOnly := false
	filter := ""
	for i := 0; i < len(args); i++ {
		switch args[i] {
		case "--repo":
			continue
		case "--list":
			listOnly = true
		case "--filter":
			if i+1 >= len(args) {
				_, _ = fmt.Fprintln(stderr, "--filter requires a regexp pattern")
				return 2
			}
			i++
			filter = args[i]
		default:
			if strings.HasPrefix(args[i], "--filter=") {
				filter = strings.TrimPrefix(args[i], "--filter=")
				continue
			}
			_, _ = fmt.Fprintf(stderr, "unknown repo test flag %q\n", args[i])
			return 2
		}
	}

	if listOnly {
		pattern := "."
		if filter != "" {
			pattern = filter
		}
		cmd := exec.Command("go", "test", "-list", pattern, "./...")
		cmd.Dir = root
		cmd.Stdout = stdout
		cmd.Stderr = stderr
		if err := cmd.Run(); err != nil {
			return 1
		}
		return 0
	}

	goArgs := []string{"test", "-json", "-count=1"}
	if filter != "" {
		goArgs = append(goArgs, "-run", filter)
	}
	goArgs = append(goArgs, "./...")

	started := time.Now().UTC()
	runID := started.Format("20060102-150405.000")
	logsDir := filepath.Join(root, "logs")
	if err := os.MkdirAll(logsDir, 0o755); err != nil {
		_, _ = fmt.Fprintf(stderr, "mkdir logs: %v\n", err)
		return 1
	}

	cmd := exec.Command("go", goArgs...)
	cmd.Dir = root
	var rawOut bytes.Buffer
	cmd.Stdout = &rawOut
	cmd.Stderr = &rawOut
	runErr := cmd.Run()
	finished := time.Now().UTC()

	var logBuf bytes.Buffer
	cases := make([]recordedTestCase, 0)
	passCount, failCount, skipCount := 0, 0, 0

	scanner := bufio.NewScanner(&rawOut)
	for scanner.Scan() {
		line := scanner.Bytes()
		var ev goTestEvent
		if err := json.Unmarshal(line, &ev); err != nil {
			logBuf.Write(line)
			logBuf.WriteByte('\n')
			continue
		}
		if ev.Output != "" {
			logBuf.WriteString(ev.Output)
		}
		if ev.Test != "" && (ev.Action == "pass" || ev.Action == "fail" || ev.Action == "skip") {
			cases = append(cases, recordedTestCase{
				Name:       ev.Test,
				Package:    ev.Package,
				Status:     ev.Action,
				ElapsedSec: ev.Elapsed,
			})
			switch ev.Action {
			case "pass":
				passCount++
			case "fail":
				failCount++
			case "skip":
				skipCount++
			}
		}
	}

	logFileName := runID + ".log"
	jsonFileName := runID + ".json"
	_ = os.WriteFile(filepath.Join(logsDir, logFileName), logBuf.Bytes(), 0o644)

	record := recordedTestRun{
		Schema:     "dialtone.test.run.v1",
		ID:         runID,
		Plugin:     pluginName,
		StartedAt:  started.Format(time.RFC3339Nano),
		FinishedAt: finished.Format(time.RFC3339Nano),
		DurationMS: finished.Sub(started).Milliseconds(),
		OK:         runErr == nil && failCount == 0,
		Pass:       passCount,
		Fail:       failCount,
		Skip:       skipCount,
		LogFile:    logFileName,
		Cases:      cases,
	}
	recBytes, _ := json.MarshalIndent(record, "", "  ")
	recBytes = append(recBytes, '\n')
	_ = os.WriteFile(filepath.Join(logsDir, jsonFileName), recBytes, 0o644)
	_ = os.WriteFile(filepath.Join(logsDir, "state.json"), recBytes, 0o644)

	for _, c := range cases {
		_, _ = fmt.Fprintf(stdout, "[%s] %s (%.3fs)\n", strings.ToUpper(c.Status), c.Name, c.ElapsedSec)
	}
	_, _ = fmt.Fprintf(stdout, "run=%s pass=%d fail=%d skip=%d duration=%dms log=logs/%s\n",
		runID, passCount, failCount, skipCount, record.DurationMS, logFileName)

	if !record.OK {
		if logBuf.Len() > 0 {
			_, _ = fmt.Fprintln(stderr, logBuf.String())
		}
		return 1
	}
	return 0
}
