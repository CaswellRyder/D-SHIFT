package laptop

import (
	"bytes"
	"net"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
)

func TestOperatorCameraUsesBoundPiPortalAndCollapsesRequests(t *testing.T) {
	var calls atomic.Int32
	image := []byte{0xff, 0xd8, 0xff, 0xd9}
	portal := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		calls.Add(1)
		ip, _, err := net.SplitHostPort(r.RemoteAddr)
		if err != nil || ip != "127.0.0.1" || r.Method != http.MethodGet || r.URL.String() != "/camera.jpg" {
			t.Errorf("unexpected Pi request: %s %s from %s", r.Method, r.URL, r.RemoteAddr)
		}
		w.Header().Set("Content-Type", "image/jpeg")
		w.Write(image)
	}))
	defer portal.Close()

	camera, err := CameraProxy(portal.URL, loopbackInterface(t))
	if err != nil {
		t.Fatal(err)
	}
	const host = "127.0.0.1:8782"
	h := Dashboard(host, HandlerWithCamera(nil, host, camera), nil)
	const endpoint = "http://" + host + "/api/camera.jpg?t=1"
	var requests sync.WaitGroup
	for range 8 {
		requests.Go(func() {
			w := httptest.NewRecorder()
			h.ServeHTTP(w, httptest.NewRequest("GET", endpoint, nil))
			if w.Code != http.StatusOK || w.Header().Get("Content-Type") != "image/jpeg" ||
				w.Header().Get("Cache-Control") != "no-store" || !bytes.Equal(w.Body.Bytes(), image) {
				t.Errorf("camera status=%d headers=%v body=%x", w.Code, w.Header(), w.Body.Bytes())
			}
		})
	}
	requests.Wait()
	for _, tc := range []struct {
		method, origin string
		status         int
	}{
		{"GET", "http://other.invalid", http.StatusForbidden},
		{"POST", "", http.StatusMethodNotAllowed},
	} {
		r := httptest.NewRequest(tc.method, endpoint, nil)
		r.Header.Set("Origin", tc.origin)
		w := httptest.NewRecorder()
		h.ServeHTTP(w, r)
		if w.Code != tc.status {
			t.Errorf("%s with origin %q returned %d", tc.method, tc.origin, w.Code)
		}
	}

	missing, err := CameraProxy(portal.URL, "dtr-missing-interface")
	if err != nil {
		t.Fatal(err)
	}
	w := httptest.NewRecorder()
	HandlerWithCamera(nil, host, missing).ServeHTTP(w, httptest.NewRequest("GET", endpoint, nil))
	if w.Code != http.StatusServiceUnavailable || !strings.Contains(w.Body.String(), `"error":"camera_unavailable"`) {
		t.Fatalf("missing interface did not fail closed: %d %s", w.Code, w.Body)
	}
	if calls.Load() != 1 {
		t.Fatalf("expected one upstream GET, got %d", calls.Load())
	}
}
