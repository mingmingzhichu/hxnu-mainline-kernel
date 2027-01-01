#ifndef _SYS_DARWIN_AP_H_
#define _SYS_DARWIN_AP_H_

#include <stdbool.h>
#include <stdint.h>

#define DARWIN_AP_SSID_MAX 32u
#define DARWIN_AP_PASS_MIN 8u
#define DARWIN_AP_PASS_MAX 63u
#define DARWIN_AP_CLIENTS_MAX 8u

struct darwin_ap_config {
	uint32_t enable;
	uint32_t channel;
	uint8_t ssid_len;
	uint8_t pass_len;
	uint8_t reserved[2];
	uint8_t ssid[DARWIN_AP_SSID_MAX];
	uint8_t passphrase[DARWIN_AP_PASS_MAX + 1u];
};

struct darwin_ap_status {
	uint32_t active;
	uint32_t channel;
	uint32_t frequency;
	uint32_t client_count;
	int32_t last_error;
	uint8_t bssid[6];
	uint8_t ssid_len;
	uint8_t reserved;
	uint8_t ssid[DARWIN_AP_SSID_MAX];
	uint8_t clients[DARWIN_AP_CLIENTS_MAX][6];
};

struct darwin_hotspot_nat_cfg {
	uint32_t enable;
	uint32_t upstream_unit;
	uint32_t upstream_ip;
	uint32_t upstream_mask;
	uint32_t gateway_ip;
	uint32_t ap_ip;
	uint32_t ap_mask;
};

#ifdef KERNEL
struct darwin_ap_ops {
	int (*start)(const struct darwin_ap_config *cfg);
	int (*stop)(void);
	void (*status)(struct darwin_ap_status *st);
};

void darwin_ap_attach(const struct darwin_ap_ops *ops);
int darwin_ap_configure(const struct darwin_ap_config *cfg);
void darwin_ap_get_status(struct darwin_ap_status *st);
#endif

#endif
