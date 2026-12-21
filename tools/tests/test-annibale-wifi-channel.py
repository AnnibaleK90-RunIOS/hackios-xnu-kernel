#!/usr/bin/env python3
"""Exercise VHT selection and the association request with simulated 5 GHz channels."""
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[2] / 'wifi/lx/src'
join = (src / 'lx_join.c').read_text()
mac = (src / 'lx_80211.c').read_text()


def function(source, name):
    start = source.index('\n' + name + '(')
    return source[source.rindex('\n', 0, start):source.index('\n}', start) + 2] + '\n'


code = r'''
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
enum { NUM_NL80211_BANDS = 2, NL80211_BAND_5GHZ = 1,
       IEEE80211_CHAN_DISABLED = 1, IEEE80211_CHAN_NO_80MHZ = 2, IEEE80211_CHAN_NO_160MHZ = 4,
       IEEE80211_CHAN_NO_HT40PLUS = 8, IEEE80211_CHAN_NO_HT40MINUS = 16,
       NL80211_CHAN_WIDTH_20 = 20, NL80211_CHAN_WIDTH_40 = 40, NL80211_CHAN_WIDTH_80 = 80,
       NL80211_CHAN_WIDTH_160 = 160, IEEE80211_VHT_CHANWIDTH_80MHZ = 1,
       IEEE80211_VHT_CHANWIDTH_160MHZ = 2, IEEE80211_VHT_CHANWIDTH_80P80MHZ = 3,
       IEEE80211_HT_CAP_SUP_WIDTH_20_40 = 2, IEEE80211_HT_CAP_SGI_40 = 64,
       IEEE80211_HT_CAP_SM_PS = 12, IEEE80211_HT_CAP_SM_PS_SHIFT = 2, WLAN_HT_CAP_SM_PS_DISABLED = 3,
       IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_MASK = 12, IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160MHZ = 4,
       IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160_80PLUS80MHZ = 8, IEEE80211_VHT_CAP_SHORT_GI_160 = 64 };
#define IEEE80211_VHT_CAP_EXT_NSS_BW_MASK (3u << 30)
struct linuxkpi_ieee80211_channel { unsigned center_freq, band, flags, max_power; };
struct ieee80211_supported_band {
    int n_channels, n_bitrates;
    struct { int bitrate; } bitrates[1];
    struct linuxkpi_ieee80211_channel channels[8];
    struct { bool ht_supported; unsigned cap, ampdu_factor, ampdu_density; uint8_t mcs[16]; } ht_cap;
    struct { bool vht_supported; unsigned cap; uint8_t vht_mcs[8]; } vht_cap;
};
struct wiphy { struct ieee80211_supported_band *bands[2]; };
struct cfg80211_chan_def { struct linuxkpi_ieee80211_channel *chan; unsigned width, center_freq1; };
struct lx_target { uint8_t elements[48]; unsigned elements_length, capability; };
struct lx_radio {
    struct lx_target target;
    struct wiphy *wiphy;
    struct { struct cfg80211_chan_def def; } *channel;
    struct { struct { unsigned basic_rates; } bss_conf; } *vif;
    unsigned width, want_length;
    uint8_t want[32], rsn[24];
};
static unsigned lx_channel_of(unsigned f) { return (f - 5000) / 5; }
static const uint8_t wmm[] = {0, 0x50, 0xf2, 2};
'''
for name in ['lx_element', 'lx_vendor_element', 'linuxkpi_ieee80211_get_channel']:
    code += function(mac, name)
for name in ['request_elements', 'vht_channel_allowed', 'station_width']:
    code += function(join, name)
code += r'''
static struct ieee80211_supported_band band;
static struct wiphy phy = {.bands = {NULL, &band}};
static void check(unsigned primary, unsigned encoding, unsigned seg0, unsigned seg1,
                  unsigned width, unsigned center) {
    struct lx_radio r = {.wiphy = &phy};
    __typeof__(*r.channel) channel = {0};
    uint8_t out[300];
    r.channel = &channel;
    uint8_t *e = r.target.elements;
    e[0] = 61; e[1] = 22; e[3] = primary % 2 ? 7 : 5;
    e[24] = 192; e[25] = 5; e[26] = encoding; e[27] = seg0; e[28] = seg1;
    e[31] = 45; e[33] = 191; r.target.elements_length = 35;
    station_width(&r, &band.channels[primary], &channel.def);
    assert(channel.def.width == width && r.width == width && channel.def.center_freq1 == center);
    unsigned n = request_elements(&r, out, 4);
    const uint8_t *ht = lx_element(out, n, 45), *vht = lx_element(out, n, 191);
    assert(ht && (ht[2] & 12) == 12 && vht && vht[1] == 12);
    assert((vht[2] & 76) == (width == 160 ? 68 : 0));
    assert((vht[5] & 192) == (width == 160 ? 192 : 0));
}
int main(void) {
    band.n_channels = 8;
    for (int i = 0; i < 8; ++i) {
        band.channels[i].center_freq = 5180 + 20 * i;
        band.channels[i].band = NL80211_BAND_5GHZ;
    }
    band.ht_cap.ht_supported = band.vht_cap.vht_supported = true;
    band.ht_cap.cap = 2; band.vht_cap.cap = 68 | (3u << 30);
    check(0, 2, 50, 0, 160, 5250);
    check(0, 1, 42, 50, 160, 5250);
    check(7, 1, 58, 50, 160, 5250);
    check(0, 3, 42, 106, 80, 5210);
    check(0, 1, 58, 50, 40, 5190);
    for (int i = 0; i < 8; ++i) {
        band.channels[i].flags = IEEE80211_CHAN_NO_160MHZ;
        check(0, 1, 42, 50, 80, 5210);
        band.channels[i].flags = 0;
    }
    band.channels[7].flags = IEEE80211_CHAN_DISABLED;
    check(0, 2, 50, 0, 80, 5210);
    band.channels[2].flags = IEEE80211_CHAN_NO_80MHZ;
    check(0, 1, 42, 50, 40, 5190);
    band.channels[1].flags = IEEE80211_CHAN_DISABLED;
    check(0, 1, 42, 50, 20, 5180);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'channel'
    subprocess.run(['clang', '-std=gnu11', '-Wall', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', binary], input=code, text=True, check=True)
    subprocess.run([binary], check=True)
