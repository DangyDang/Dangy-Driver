#ifndef RTT_H
#define RTT_H
#include <stdint.h>
#include <stddef.h>

void   rtt_init(void);
size_t rtt_write(const uint8_t *data, size_t len);  /* all or 0      */
size_t rtt_tx_free(void);
int    rtt_getc(void);                              /* -1 if empty */

/* simulation / test only (acts as the host)        */
void   rtt_host_put(const uint8_t *d, size_t n);
size_t rtt_host_get(uint8_t *d, size_t max);

#endif
