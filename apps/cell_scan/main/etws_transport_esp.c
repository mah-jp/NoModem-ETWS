/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ESP-IDF esp_http_client transport backend for etws_api. */
#ifdef ESP_PLATFORM

#include "etws_api.h"

#include <errno.h>
#include <string.h>

#include "sdkconfig.h"
#include "esp_http_client.h"
#include "esp_log.h"

#if CONFIG_ETWS_API_HTTPS_ENABLE
#include "esp_crt_bundle.h"
#endif

static const char *TAG = "etws_http";

static esp_http_client_method_t map_method(const char *m)
{
	if (!m) return HTTP_METHOD_POST;
	if (strcmp(m, "GET") == 0) return HTTP_METHOD_GET;
	if (strcmp(m, "PUT") == 0) return HTTP_METHOD_PUT;
	if (strcmp(m, "PATCH") == 0) return HTTP_METHOD_PATCH;
	if (strcmp(m, "DELETE") == 0) return HTTP_METHOD_DELETE;
	return HTTP_METHOD_POST;
}

static esp_err_t http_event_cb(esp_http_client_event_t *evt)
{
	if (!evt || !evt->user_data) return ESP_OK;
	etws_http_resp_t *resp = (etws_http_resp_t *)evt->user_data;

	if (evt->event_id == HTTP_EVENT_ON_DATA && evt->data && evt->data_len > 0) {
		size_t avail = sizeof(resp->body) - 1U - resp->body_len;
		size_t copy_len = (size_t)evt->data_len;
		if (copy_len > avail) copy_len = avail;
		if (copy_len > 0) {
			memcpy(resp->body + resp->body_len, evt->data, copy_len);
			resp->body_len += copy_len;
			resp->body[resp->body_len] = '\0';
		}
	}
	return ESP_OK;
}

static int esp_http_send(const etws_http_req_t *req, etws_http_resp_t *resp, void *ctx)
{
	(void)ctx;
	if (!req || !resp) return -EINVAL;
	memset(resp, 0, sizeof(*resp));

	esp_http_client_config_t cfg = {
		.url = req->url,
		.method = map_method(req->method),
		.timeout_ms = (int)(req->timeout_ms > 0 ? req->timeout_ms : 5000U),
		.event_handler = http_event_cb,
		.user_data = resp,
#if CONFIG_ETWS_API_HTTPS_ENABLE
		.crt_bundle_attach = esp_crt_bundle_attach,
#endif
	};

	esp_http_client_handle_t client = esp_http_client_init(&cfg);
	if (!client) {
		resp->err = -ENOMEM;
		return -ENOMEM;
	}

	for (size_t i = 0; i < req->num_headers; i++) {
		(void)esp_http_client_set_header(client, req->headers[i].name, req->headers[i].value);
	}
	if (req->body_len > 0) {
		(void)esp_http_client_set_post_field(client, req->body, (int)req->body_len);
	}

	esp_err_t err = esp_http_client_perform(client);
	if (err == ESP_OK) {
		resp->status_code = esp_http_client_get_status_code(client);
		resp->err = 0;
	} else {
		ESP_LOGW(TAG, "HTTP request failed: %s", esp_err_to_name(err));
		resp->err = (err == ESP_ERR_HTTP_CONNECT || err == ESP_ERR_TIMEOUT) ? -ETIMEDOUT : -EIO;
	}

	esp_http_client_cleanup(client);
	return resp->err;
}

static const etws_http_transport_t g_esp_transport = {
	.send = esp_http_send,
	.ctx = NULL,
};

const etws_http_transport_t *etws_transport_esp_default(void)
{
	return &g_esp_transport;
}

#endif /* ESP_PLATFORM */
