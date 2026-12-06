package main

import (
	"archive/tar"
	"io"
	"os"
	"testing"
)

func TestEmbeddedBinariesBundle(t *testing.T) {
	tarPath, err := buildEmbeddedTar()
	if err != nil {
		t.Fatalf("buildEmbeddedTar: %v", err)
	}
	defer os.Remove(tarPath)

	f, err := os.Open(tarPath)
	if err != nil {
		t.Fatalf("open tar: %v", err)
	}
	defer f.Close()

	tr := tar.NewReader(f)
	found := map[string]int64{}
	for {
		h, err := tr.Next()
		if err == io.EOF {
			break
		}
		if err != nil {
			t.Fatalf("tar next: %v", err)
		}
		if h.Size < 10000 {
			t.Fatalf("binary %s unexpectedly small: %d bytes", h.Name, h.Size)
		}
		found[h.Name] = h.Size
	}
	if found["robot-jetson"] == 0 || found["robot-revpi"] == 0 {
		t.Fatalf("missing embedded binaries: %+v", found)
	}
}

func TestScpAndURLHostFormatting(t *testing.T) {
	if got := formatScpHost("fe80::1%enP8p1s0"); got != "[fe80::1%enP8p1s0]" {
		t.Fatalf("formatScpHost ipv6 = %q", got)
	}
	if got := formatScpHost("192.168.1.33"); got != "192.168.1.33" {
		t.Fatalf("formatScpHost ipv4 = %q", got)
	}
	if got := formatURLHost("fe80::1%enP8p1s0"); got != "[fe80::1%25enP8p1s0]" {
		t.Fatalf("formatURLHost ipv6 = %q", got)
	}
}
