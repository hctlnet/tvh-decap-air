/* ref-air <capture> <mode> ... - what the receivers gave before they were this plugin, when a
 * libdvbdab had them (its branch feat/sdr-dab): for comparisons with the stages.
 *   eti                            the ETI frames of the DAB block in the samples (dvbdab_air_*)
 *   fm  <Hz> <offset in Hz> [aac]  the TS of an FM station that far from the middle of the samples
 *   am  <Hz> <offset in Hz> [aac]  and of an AM one
 * The capture is unsigned 8-bit I/Q at 2.048 Msps. To stdout. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dvbdab/dvbdab_c.h>

static void put(void *o, const uint8_t *d, size_t len) { (void)o; if (d && len) fwrite(d, 1, len, stdout); }

int main(int argc, char **argv)
{
  static uint8_t buf[188 * 512];
  const char *mode = argc > 2 ? argv[2] : "";
  FILE *f = argc > 2 ? fopen(argv[1], "rb") : NULL;
  dvbdab_streamer_config_t cfg;
  dvbdab_streamer_t *st = NULL;
  dvbdab_air_t *air = NULL;
  size_t n;

  if (f == NULL) return 2;
  dvbdab_set_log_level(DVBDAB_LOG_ERROR);
  memset(&cfg, 0, sizeof(cfg));
  cfg.pid = 1;
  if (!strcmp(mode, "eti") && argc == 3) {
    air = dvbdab_air_create();
    if (air == NULL) return 1;
    dvbdab_air_set_eti_callback(air, put, NULL);
  } else if ((!strcmp(mode, "fm") || !strcmp(mode, "am")) && argc >= 5) {
    cfg.format = mode[0] == 'f' ? DVBDAB_FORMAT_FM_CU8 : DVBDAB_FORMAT_AM_CU8;
    st = dvbdab_streamer_create(&cfg);
    if (st == NULL) return 1;
    if (mode[0] == 'f')
      dvbdab_streamer_set_fm(st, strtoul(argv[3], NULL, 10), atoi(argv[4]), 50,
                             argc > 5 ? DVBDAB_FM_AUDIO_AAC : DVBDAB_FM_AUDIO_MP2);
    else
      dvbdab_streamer_set_am(st, strtoul(argv[3], NULL, 10), atoi(argv[4]),
                             argc > 5 ? DVBDAB_FM_AUDIO_AAC : DVBDAB_FM_AUDIO_MP2);
    dvbdab_streamer_set_output(st, put, NULL);
  } else return 2;
  while ((n = fread(buf, 1, sizeof(buf), f)) >= 2) {
    n -= n % 2;
    if (air) dvbdab_air_feed_cu8(air, buf, n);
    else dvbdab_streamer_feed(st, buf, n);
  }
  if (air) dvbdab_air_destroy(air);
  if (st) dvbdab_streamer_destroy(st);
  fclose(f);
  return 0;
}
