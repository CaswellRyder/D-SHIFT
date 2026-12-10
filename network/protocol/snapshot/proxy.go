// Package snapshot serves a cached JPEG from a fixed upstream camera endpoint.
package snapshot

import (
	"encoding/json"
	"io"
	"mime"
	"net/http"
	"strconv"
	"strings"
	"sync"
	"time"
	"unicode"
)

const (
	maxJPEG   = 2 << 20
	maxDetail = 160
)

type result struct {
	image  []byte
	detail string
}

type fetch struct {
	done chan struct{}
	result
}

func Proxy(endpoint string, transport http.RoundTripper, timeout, ttl, errorTTL time.Duration) http.Handler {
	client := &http.Client{
		Transport: transport, Timeout: timeout,
		CheckRedirect: func(*http.Request, []*http.Request) error { return http.ErrUseLastResponse },
	}
	var mu sync.Mutex
	var cached result
	var expires time.Time
	var pending *fetch
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		mu.Lock()
		switch {
		case time.Now().Before(expires):
			got := cached
			mu.Unlock()
			got.reply(w, r)
		case pending != nil:
			active := pending
			mu.Unlock()
			select {
			case <-active.done:
				active.reply(w, r)
			case <-r.Context().Done():
			}
		default:
			active := &fetch{done: make(chan struct{})}
			pending = active
			mu.Unlock()

			got := read(client, endpoint)
			lifetime := ttl
			if got.detail != "" {
				lifetime = errorTTL
			}
			mu.Lock()
			cached, expires = got, time.Now().Add(lifetime)
			active.result = got
			close(active.done)
			pending = nil
			mu.Unlock()
			got.reply(w, r)
		}
	})
}

func read(client *http.Client, endpoint string) result {
	resp, err := client.Get(endpoint)
	if err != nil {
		return result{detail: "upstream request failed"}
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return result{detail: upstreamDetail(resp)}
	}
	contentType, _, _ := mime.ParseMediaType(resp.Header.Get("Content-Type"))
	if contentType != "image/jpeg" {
		return result{detail: "upstream did not return a JPEG"}
	}
	image, err := io.ReadAll(io.LimitReader(resp.Body, maxJPEG+1))
	switch {
	case err != nil || len(image) == 0:
		return result{detail: "could not read upstream image"}
	case len(image) > maxJPEG:
		return result{detail: "upstream image exceeds 2 MiB"}
	}
	return result{image: image}
}

// upstreamDetail keeps the reason a camera hop gave for a 503 (for example
// "Waiting for a camera frame"), so the console can tell a waking camera from a
// missing service. Any other failure is reported by its status code.
func upstreamDetail(resp *http.Response) string {
	fallback := "upstream returned HTTP " + strconv.Itoa(resp.StatusCode)
	contentType, _, _ := mime.ParseMediaType(resp.Header.Get("Content-Type"))
	if resp.StatusCode != http.StatusServiceUnavailable || contentType != "application/json" {
		return fallback
	}
	var body struct {
		Error  string `json:"error"`
		Detail string `json:"detail"`
	}
	if json.NewDecoder(io.LimitReader(resp.Body, 1024)).Decode(&body) != nil {
		return fallback
	}
	detail := body.Detail
	if detail == "" && body.Error != "camera_unavailable" {
		detail = body.Error
	}
	detail = strings.TrimSpace(strings.Map(func(r rune) rune {
		if unicode.IsControl(r) {
			return -1
		}
		return r
	}, detail))
	if detail == "" {
		return fallback
	}
	if runes := []rune(detail); len(runes) > maxDetail {
		detail = string(runes[:maxDetail])
	}
	return detail
}

func (got result) reply(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Cache-Control", "no-store")
	if got.detail != "" {
		Unavailable(w, r, got.detail)
		return
	}
	w.Header().Set("Content-Type", "image/jpeg")
	w.Header().Set("Content-Length", strconv.Itoa(len(got.image)))
	if r.Method != http.MethodHead {
		w.Write(got.image)
	}
}

func Unavailable(w http.ResponseWriter, r *http.Request, detail string) {
	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusServiceUnavailable)
	if r.Method != http.MethodHead {
		json.NewEncoder(w).Encode(struct {
			Error  string `json:"error"`
			Detail string `json:"detail"`
		}{"camera_unavailable", detail})
	}
}
