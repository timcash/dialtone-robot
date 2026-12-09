package main

import (
	"encoding/json"
	"fmt"
	"io"
	"strings"
)

type authStatusReport struct {
	Provider   string `json:"provider"`
	Target     string `json:"target"`
	Kind       string `json:"kind"`
	Configured bool   `json:"configured"`
	Verified   bool   `json:"verified"`
	Status     string `json:"status"`
	NextStep   string `json:"next_step"`
}

const authUsage = `usage: dialtone robot auth <status|help> [--json]

Provider-neutral authentication status contract:
  Exit 0: verified (or help)
  Exit 1: unconfigured, unverified, or unavailable
  Exit 2: invalid syntax

This plugin reads no external credentials, opens no browser, contacts no
network, saves no tokens, and changes no access.
`

func runAuth(args []string, stdout, stderr io.Writer) int {
	if len(args) == 0 || isHelpArg(args[0]) {
		_, _ = fmt.Fprint(stdout, authUsage)
		return 0
	}
	if args[0] != "status" {
		_, _ = fmt.Fprintf(stderr, "unknown auth subcommand %q\n%s", args[0], authUsage)
		return 2
	}
	wantJSON := false
	for _, a := range args[1:] {
		switch a {
		case "--json":
			wantJSON = true
		case "-h", "--help", "help":
			_, _ = fmt.Fprint(stdout, authUsage)
			return 0
		default:
			_, _ = fmt.Fprintf(stderr, "unknown auth status flag %q\n", a)
			return 2
		}
	}

	report := authenticationStatus()
	if wantJSON {
		enc := json.NewEncoder(stdout)
		enc.SetIndent("", "  ")
		_ = enc.Encode(report)
	} else {
		_, _ = fmt.Fprintf(stdout, "status:     %s\nconfigured: %v\nverified:   %v\nnext_step:  %s\n",
			report.Status, report.Configured, report.Verified, report.NextStep)
	}
	if report.Verified {
		return 0
	}
	return 1
}

func authenticationStatus() authStatusReport {
	return authStatusReport{
		Provider:   "",
		Target:     "",
		Kind:       "",
		Configured: false,
		Verified:   false,
		Status:     "not_configured",
		NextStep:   "no external provider auth required for dialtone-robot",
	}
}

func isHelpArg(s string) bool {
	switch strings.ToLower(strings.TrimSpace(s)) {
	case "help", "-h", "--help":
		return true
	default:
		return false
	}
}
