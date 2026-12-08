package laptop

import (
	"context"
	"errors"
	"net"
	"net/http"
	"net/url"
	"time"

	"dtr.local/link/protocol/snapshot"
)

func CameraProxy(portal, interfaceName string) (http.Handler, error) {
	base, err := url.Parse(portal)
	if err != nil || (base.Scheme != "http" && base.Scheme != "https") || base.Hostname() == "" ||
		base.User != nil || base.RawQuery != "" || base.Fragment != "" {
		return nil, errors.New("invalid Pi portal URL")
	}
	transport := &http.Transport{}
	if interfaceName != "" {
		transport.DisableKeepAlives = true
		transport.DialContext = func(ctx context.Context, _, address string) (net.Conn, error) {
			host, port, err := net.SplitHostPort(address)
			if err != nil {
				return nil, err
			}
			peers, err := net.DefaultResolver.LookupIP(ctx, "ip4", host)
			if err != nil {
				return nil, err
			}
			for _, peer := range peers {
				local, err := interfaceIP(interfaceName, peer)
				if err == nil {
					dialer := net.Dialer{LocalAddr: &net.TCPAddr{IP: local}}
					return dialer.DialContext(ctx, "tcp4", net.JoinHostPort(peer.String(), port))
				}
			}
			return nil, ErrLink
		}
	}
	const interval = 350 * time.Millisecond
	return snapshot.Proxy(base.JoinPath("camera.jpg").String(), transport, 2500*time.Millisecond, interval, interval), nil
}
