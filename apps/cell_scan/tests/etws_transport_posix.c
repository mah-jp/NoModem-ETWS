/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* POSIX TCP socket HTTP/1.1 transport for host tests against local mock Home Assistant server. */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "etws_api.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

static int64_t now_mono_ms(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}

static int parse_http_url(const char *url, char *host, size_t host_cap,
			  char *port, size_t port_cap, char *path, size_t path_cap)
{
	if (!url || strncmp(url, "http://", 7) != 0) return -ENOTSUP;
	const char *p = url + 7;
	if (*p == '\0') return -EINVAL;

	const char *slash = strchr(p, '/');
	const char *authority_end = slash ? slash : (p + strlen(p));
	if (authority_end == p) return -EINVAL;

	const char *colon = NULL;
	if (*p == '[') {
		const char *rbr = memchr(p, ']', (size_t)(authority_end - p));
		if (!rbr) return -EINVAL;
		size_t hlen = (size_t)(rbr - (p + 1));
		if (hlen == 0 || hlen >= host_cap) return -ENAMETOOLONG;
		memcpy(host, p + 1, hlen);
		host[hlen] = '\0';
		if (rbr + 1 < authority_end && rbr[1] == ':') colon = rbr + 1;
	} else {
		colon = memchr(p, ':', (size_t)(authority_end - p));
		size_t hlen = (size_t)((colon ? colon : authority_end) - p);
		if (hlen == 0 || hlen >= host_cap) return -ENAMETOOLONG;
		memcpy(host, p, hlen);
		host[hlen] = '\0';
	}

	if (colon && colon + 1 < authority_end) {
		size_t plen = (size_t)(authority_end - (colon + 1));
		if (plen == 0 || plen >= port_cap) return -EINVAL;
		memcpy(port, colon + 1, plen);
		port[plen] = '\0';
	} else {
		snprintf(port, port_cap, "80");
	}

	if (slash && *slash != '\0') {
		size_t path_len = strlen(slash);
		if (path_len >= path_cap) return -ENAMETOOLONG;
		memcpy(path, slash, path_len + 1U);
	} else {
		snprintf(path, path_cap, "/");
	}
	return 0;
}

static int connect_with_timeout(const char *host, const char *port, int64_t deadline_ms)
{
	struct addrinfo hints = {0};
	hints.ai_family = AF_UNSPEC;
	hints.ai_socktype = SOCK_STREAM;

	struct addrinfo *res = NULL;
	int gai = getaddrinfo(host, port, &hints, &res);
	if (gai != 0 || !res) {
		return -EHOSTUNREACH;
	}

	int last_err = -ECONNREFUSED;
	int connected_fd = -1;

	for (struct addrinfo *rp = res; rp != NULL; rp = rp->ai_next) {
		int fd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
		if (fd < 0) {
			last_err = -errno;
			continue;
		}
		int flags = fcntl(fd, F_GETFL, 0);
		if (flags >= 0) (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);

		int rc = connect(fd, rp->ai_addr, rp->ai_addrlen);
		if (rc == 0) {
			connected_fd = fd;
			break;
		}
		if (errno != EINPROGRESS) {
			last_err = -errno;
			close(fd);
			continue;
		}

		int64_t rem = deadline_ms - now_mono_ms();
		if (rem <= 0) {
			last_err = -ETIMEDOUT;
			close(fd);
			break;
		}
		struct pollfd pfd = {.fd = fd, .events = POLLOUT};
		int prc = poll(&pfd, 1, (int)rem);
		if (prc == 0) {
			last_err = -ETIMEDOUT;
			close(fd);
			continue;
		}
		if (prc < 0) {
			last_err = -errno;
			close(fd);
			continue;
		}
		int so_err = 0;
		socklen_t slen = sizeof(so_err);
		if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) < 0) {
			last_err = -errno;
			close(fd);
			continue;
		}
		if (so_err != 0) {
			last_err = -so_err;
			close(fd);
			continue;
		}
		connected_fd = fd;
		break;
	}

	freeaddrinfo(res);
	return connected_fd >= 0 ? connected_fd : last_err;
}

static int send_all_deadline(int fd, const char *buf, size_t len, int64_t deadline_ms)
{
	size_t off = 0;
	while (off < len) {
		int64_t rem = deadline_ms - now_mono_ms();
		if (rem <= 0) return -ETIMEDOUT;
		struct pollfd pfd = {.fd = fd, .events = POLLOUT};
		int prc = poll(&pfd, 1, (int)rem);
		if (prc == 0) return -ETIMEDOUT;
		if (prc < 0) {
			if (errno == EINTR) continue;
			return -errno;
		}
#ifdef MSG_NOSIGNAL
		ssize_t w = send(fd, buf + off, len - off, MSG_NOSIGNAL);
#else
		ssize_t w = send(fd, buf + off, len - off, 0);
#endif
		if (w < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
			return -errno;
		}
		if (w == 0) return -ECONNRESET;
		off += (size_t)w;
	}
	return 0;
}

static int posix_http_send(const etws_http_req_t *req, etws_http_resp_t *resp, void *ctx)
{
	(void)ctx;
	if (!req || !resp) return -EINVAL;
	memset(resp, 0, sizeof(*resp));

	char host[128], port[16], path[ETWS_CFG_URL_MAX];
	int rc = parse_http_url(req->url, host, sizeof(host), port, sizeof(port), path, sizeof(path));
	if (rc != 0) {
		resp->err = rc;
		return rc;
	}

	uint32_t timeout_ms = req->timeout_ms >= 50U ? req->timeout_ms : 5000U;
	int64_t deadline_ms = now_mono_ms() + (int64_t)timeout_ms;

	int fd = connect_with_timeout(host, port, deadline_ms);
	if (fd < 0) {
		resp->err = fd;
		return fd;
	}

	char raw_req[2560];
	int pos = snprintf(raw_req, sizeof(raw_req),
			   "%s %s HTTP/1.1\r\n"
			   "Host: %s:%s\r\n"
			   "Connection: close\r\n",
			   req->method[0] ? req->method : "POST",
			   path, host, port);
	if (pos < 0 || (size_t)pos >= sizeof(raw_req)) {
		close(fd);
		resp->err = -ENOSPC;
		return -ENOSPC;
	}

	if (req->body_len > 0U || strcmp(req->method, "POST") == 0 || strcmp(req->method, "PUT") == 0) {
		int n = snprintf(raw_req + pos, sizeof(raw_req) - (size_t)pos,
				 "Content-Length: %zu\r\n", req->body_len);
		if (n < 0 || (size_t)(pos + n) >= sizeof(raw_req)) {
			close(fd);
			resp->err = -ENOSPC;
			return -ENOSPC;
		}
		pos += n;
	}

	for (size_t i = 0; i < req->num_headers && i < ETWS_HTTP_MAX_HEADERS; i++) {
		if (!req->headers[i].name[0]) continue;
		int n = snprintf(raw_req + pos, sizeof(raw_req) - (size_t)pos,
				 "%s: %s\r\n", req->headers[i].name, req->headers[i].value);
		if (n < 0 || (size_t)(pos + n) >= sizeof(raw_req)) {
			close(fd);
			resp->err = -ENOSPC;
			return -ENOSPC;
		}
		pos += n;
	}

	if ((size_t)pos + 2U >= sizeof(raw_req)) {
		close(fd);
		resp->err = -ENOSPC;
		return -ENOSPC;
	}
	raw_req[pos++] = '\r';
	raw_req[pos++] = '\n';

	rc = send_all_deadline(fd, raw_req, (size_t)pos, deadline_ms);
	if (rc == 0 && req->body_len > 0U) {
		rc = send_all_deadline(fd, req->body, req->body_len, deadline_ms);
	}
	if (rc != 0) {
		close(fd);
		resp->err = rc;
		return rc;
	}

	char raw_resp[4096];
	size_t rlen = 0;
	bool headers_done = false;
	size_t hdr_end_off = 0;
	long content_length = -1;

	while (rlen + 1U < sizeof(raw_resp)) {
		int64_t rem = deadline_ms - now_mono_ms();
		if (rem <= 0) {
			close(fd);
			resp->err = -ETIMEDOUT;
			return -ETIMEDOUT;
		}
		struct pollfd pfd = {.fd = fd, .events = POLLIN};
		int prc = poll(&pfd, 1, (int)rem);
		if (prc == 0) {
			close(fd);
			resp->err = -ETIMEDOUT;
			return -ETIMEDOUT;
		}
		if (prc < 0) {
			if (errno == EINTR) continue;
			rc = -errno;
			close(fd);
			resp->err = rc;
			return rc;
		}
		ssize_t n = recv(fd, raw_resp + rlen, sizeof(raw_resp) - 1U - rlen, 0);
		if (n < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
			rc = -errno;
			close(fd);
			resp->err = rc;
			return rc;
		}
		if (n == 0) break;
		rlen += (size_t)n;
		raw_resp[rlen] = '\0';

		if (!headers_done) {
			const char *hend = strstr(raw_resp, "\r\n\r\n");
			if (hend) {
				headers_done = true;
				hdr_end_off = (size_t)(hend - raw_resp) + 4U;
				const char *cl = strstr(raw_resp, "Content-Length:");
				if (!cl) cl = strstr(raw_resp, "content-length:");
				if (cl && cl < hend) {
					content_length = strtol(cl + 15, NULL, 10);
				}
			}
		}
		if (headers_done && content_length >= 0 &&
		    rlen - hdr_end_off >= (size_t)content_length) {
			break;
		}
	}
	close(fd);

	if (!headers_done || strncmp(raw_resp, "HTTP/", 5) != 0) {
		resp->err = -EBADMSG;
		return -EBADMSG;
	}
	const char *sp = strchr(raw_resp, ' ');
	if (!sp) {
		resp->err = -EBADMSG;
		return -EBADMSG;
	}
	resp->status_code = (int)strtol(sp + 1, NULL, 10);
	if (resp->status_code <= 0) {
		resp->err = -EBADMSG;
		return -EBADMSG;
	}

	size_t body_avail = rlen - hdr_end_off;
	if (content_length >= 0 && (size_t)content_length < body_avail) {
		body_avail = (size_t)content_length;
	}
	size_t copy_len = body_avail < (ETWS_HTTP_RESP_MAX - 1U) ? body_avail : (ETWS_HTTP_RESP_MAX - 1U);
	if (copy_len > 0U) {
		memcpy(resp->body, raw_resp + hdr_end_off, copy_len);
	}
	resp->body[copy_len] = '\0';
	resp->body_len = copy_len;
	resp->err = 0;
	return 0;
}

static const etws_http_transport_t g_posix_transport = {
	.send = posix_http_send,
	.ctx = NULL,
};

const etws_http_transport_t *etws_transport_posix_default(void)
{
	return &g_posix_transport;
}
