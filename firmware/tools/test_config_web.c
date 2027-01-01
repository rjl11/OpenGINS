/* Host test for the configuration over the web page (core/web/config_web.c):
 * forms posted to /config and the document the page reads, with the address
 * choices of a unit that has them (-DAPP_ETH_DHCP=1 -DAPP_WIFI_STATIC=1) and
 * of one that has not. Exits 0 when all checks pass. */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "imu_calib.h"
#include "web/config_web.h"
#include "web/web.h"

uint64_t host_time_us;

static int s_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); s_fail++; } } while (0)

/* The web server and the calibration, as far as config_web.c calls them. */
static web_post_fn s_post;
static char s_doc[WEB_DOC_MAX + 1], s_scratch[WEB_DOC_MAX];
void web_set_post_handler(web_post_fn fn) { s_post = fn; }
void web_locked(void (*fn)(void *), void *arg) { fn(arg); }
static bool s_open_ap;
void web_get_info(web_info_t *o)
{
    memset(o, 0, sizeof *o);
    if (s_open_ap) o->state = WEB_WIFI_AP;
}
char *web_json_scratch(void) { return s_scratch; }
bool web_doc_begin(web_doc_t d) { return d == WEB_DOC_CONFIG; }
void web_set_doc(web_doc_t d, const char *j, size_t n)
{
    (void)d;
    memcpy(s_doc, j, n);
    s_doc[n] = '\0';
}
int imu_calib_group_from_name(const char *n) { (void)n; return -1; }
int imu_calib_op_from_name(const char *n) { (void)n; return -1; }

static settings_t s_cur, s_boot;

/* Posts a form; if accepted, takes it as main.c does. The reply. */
static const char *post(const char *form)
{
    static char r[256];
    static unsigned rid = 1;
    char body[WEB_POST_MAX];
    size_t n = 0;
    config_cmd_t cmd;
    snprintf(body, sizeof body, "action=save&%s&rid=%u", form, rid++);
    s_post("/config", body, strlen(body), r, sizeof r - 1, &n);
    r[n] = '\0';
    if (config_web_take(&cmd)) {
        s_cur = cmd.settings;
        config_web_publish(&s_cur, &s_boot, true, "saved");
    }
    return r;
}
#define OK(form)       CHECK(strstr(post(form), "\"ok\":true") != NULL)
#define BAD(form, why) CHECK(strstr(post(form), why) != NULL)

int main(void)
{
    settings_defaults(&s_cur);
    s_boot = s_cur;
    config_web_init();
    config_web_publish(&s_cur, &s_boot, false, NULL);

    OK("ant_height_m=1.5&eth_ip=192.0.2.50&eth_mask=255.255.255.0&eth_gw=192.0.2.1");
    CHECK(s_cur.ant_height_m == 1.5f && s_cur.eth_ip[3] == 50);
    CHECK(strstr(s_doc, "\"eth_ip\":\"192.0.2.50\"") != NULL);
    BAD("eth_gw=10.0.0.1", "Ethernet gateway");
    BAD("nonsense=1", "unknown field");

#if APP_ETH_DHCP && APP_WIFI_STATIC
    CHECK(settings_eth_dhcp(&s_boot) && !settings_wifi_static(&s_boot));
    CHECK(strstr(s_doc, "\"eth_addr\":\"dhcp\"") != NULL && strstr(s_doc, "\"wifi_addr\":\"dhcp\"") != NULL);
    OK("eth_addr=static");
    CHECK(!settings_eth_dhcp(&s_cur));
    BAD("eth_addr=maybe", "dhcp or static");
    /* The addresses matter only once they are used. */
    BAD("wifi_addr=static", "Wi-Fi IP address");
    CHECK(!settings_wifi_static(&s_cur));
    OK("wifi_ip=192.0.2.60");
    BAD("wifi_addr=static&wifi_gw=192.168.2.1", "Wi-Fi gateway");
    BAD("wifi_addr=static&wifi_mask=255.0.255.0", "Wi-Fi subnet mask");
    BAD("wifi_ip=1.2.3", "IPv4 address");
    OK("wifi_addr=static&wifi_gw=192.0.2.1&wifi_dns=192.0.2.1");
    CHECK(settings_wifi_static(&s_cur) && s_cur.wifi_ip[3] == 60 && s_cur.wifi_dns[0] == 192);
    CHECK(strstr(s_doc, "\"wifi_addr\":\"static\"") != NULL && strstr(s_doc, "\"wifi_ip\":\"192.0.2.60\"") != NULL);
    CHECK(strstr(s_doc, "\"reboot_pending\":[]") != NULL); /* applied live */
    OK("wifi_addr=dhcp");
    CHECK(!settings_wifi_static(&s_cur) && s_cur.wifi_ip[3] == 60);
#else
    /* A unit with no choice: not shown, not taken, not used. */
    CHECK(strstr(s_doc, "eth_addr") == NULL && strstr(s_doc, "wifi_addr") == NULL && strstr(s_doc, "wifi_ip") == NULL);
    BAD("eth_addr=dhcp", "unknown field");
    BAD("wifi_ip=192.0.2.60", "unknown field");
    s_cur.eth_addr = SETTINGS_ADDR_DHCP;
    s_cur.wifi_addr = SETTINGS_ADDR_STATIC;
    CHECK(!settings_eth_dhcp(&s_cur) && !settings_wifi_static(&s_cur));
    CHECK(settings_validate(&s_cur) == NULL); /* a record moved from a unit that has it */
#endif
#if APP_UPLOAD
#define KEY64 "00112233445566778899aabbccddeeff00112233445566778899AABBCCDDEEFF"
    CHECK(strstr(s_doc, "\"upl_on\":\"off\"") != NULL && strstr(s_doc, "\"upl_key_set\":false") != NULL);
    BAD("upl_on=on", "Log server");
    BAD("upl_on=on&upl_host=logs.lan", "key");
    BAD("upl_key=0011", "64 hex");
    BAD("upl_key=" KEY64 "00", "64 hex");
    BAD("upl_host=http%3A%2F%2Fx", "without http");
    BAD("upl_host=a%0D%0Ab", "without http");
    BAD("upl_port=0", "upl_port");
    BAD("upl_status_s=3601", "upl_status_s");
    BAD("upl_net=ap", "choices");
    BAD("upl_x=1", "unknown field");
    BAD("upl_tls=yes", "choices");
    CHECK(strstr(s_doc, "\"upl_tls\":\"off\"") != NULL);
    OK("upl_tls=on");
    CHECK(s_cur.upl_tls == 1 && strstr(s_doc, "\"upl_tls\":\"on\"") != NULL);
    OK("upl_on=on&upl_host=logs.lan&upl_port=8081&upl_logs=all&upl_net=ethernet&upl_rate_kbs=0&upl_key=" KEY64);
    CHECK(s_cur.upl_on == 1 && s_cur.upl_port == 8081 && s_cur.upl_logs == SETTINGS_UPL_ALL && s_cur.upl_net == 2);
    CHECK(s_cur.upl_rate_kbs == 0 && s_cur.upl_key[1] == 0x11 && s_cur.upl_key[31] == 0xFF);
    CHECK(strstr(s_doc, "\"upl_key_set\":true") != NULL && strstr(s_doc, "aabbcc") == NULL && strstr(s_doc, "AABBCC") == NULL);
    /* From the open access point the rest can be saved, not these. */
    s_open_ap = true;
    OK("ant_height_m=1.6");
    BAD("upl_host=evil.lan", "open access point");
    BAD("upl_key=", "open access point");
    CHECK(strcmp(s_cur.upl_host, "logs.lan") == 0);
    s_open_ap = false;
    BAD("upl_key=", "key"); /* on without one */
    OK("upl_on=off&upl_key=");
    CHECK(!settings_upl_key_set(&s_cur));
#else
    CHECK(strstr(s_doc, "upl_") == NULL);
    BAD("upl_on=on", "unknown field");
#endif
    CHECK(strlen(s_doc) < WEB_DOC_MAX * 3u / 4u);
    if (s_fail == 0) printf("ok: config_web, document %u bytes\n", (unsigned)strlen(s_doc));
    return s_fail != 0;
}
