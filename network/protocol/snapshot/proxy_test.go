package snapshot

import (
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"testing"
	"time"
)

func TestProxyKeepsTheUpstreamReasonForUnavailable(t *testing.T) {
	cases := []struct {
		name, contentType, body string
		status                  int
		want                    string
	}{
		{"pi lab waiting", "application/json", `{"error":"Waiting for a camera frame"}`, 503, "Waiting for a camera frame"},
		{"pi portal hop", "application/json", `{"error":"camera_unavailable","detail":"upstream returned HTTP 404"}`, 503, "upstream returned HTTP 404"},
		{"bare unavailable", "application/json", `{"error":"camera_unavailable"}`, 503, "upstream returned HTTP 503"},
		{"control characters", "application/json", "{\"error\":\"bad\\u0007 frame\\n\"}", 503, "bad frame"},
		{"not json", "text/plain", "Waiting for a camera frame", 503, "upstream returned HTTP 503"},
		{"other status", "application/json", `{"error":"Not found"}`, 404, "upstream returned HTTP 404"},
		{"broken json", "application/json", `{"error":`, 503, "upstream returned HTTP 503"},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			upstream := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
				w.Header().Set("Content-Type", tc.contentType)
				w.WriteHeader(tc.status)
				w.Write([]byte(tc.body))
			}))
			defer upstream.Close()
			proxy := Proxy(upstream.URL, http.DefaultTransport, time.Second, 0, 0)
			rec := httptest.NewRecorder()
			proxy.ServeHTTP(rec, httptest.NewRequest(http.MethodGet, "/camera.jpg", nil))
			var got struct{ Error, Detail string }
			if err := json.Unmarshal(rec.Body.Bytes(), &got); err != nil {
				t.Fatal(err)
			}
			if rec.Code != http.StatusServiceUnavailable || got.Error != "camera_unavailable" || got.Detail != tc.want {
				t.Fatalf("got %d %+v, want 503 detail %q", rec.Code, got, tc.want)
			}
		})
	}
}

func TestProxyCapsAPassedThroughReason(t *testing.T) {
	long := make([]byte, 400)
	for i := range long {
		long[i] = 'x'
	}
	upstream := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		w.WriteHeader(503)
		json.NewEncoder(w).Encode(map[string]string{"error": string(long)})
	}))
	defer upstream.Close()
	rec := httptest.NewRecorder()
	Proxy(upstream.URL, http.DefaultTransport, time.Second, 0, 0).ServeHTTP(rec, httptest.NewRequest(http.MethodGet, "/", nil))
	var got struct{ Detail string }
	if err := json.Unmarshal(rec.Body.Bytes(), &got); err != nil || len(got.Detail) != maxDetail {
		t.Fatalf("detail length %d, err %v", len(got.Detail), err)
	}
}
