#ifndef AIRBAG_H
#define AIRBAG_H

/* Call once from main(), after the MX_..._Init() calls and
 * after osKernelInitialize(), but before osKernelStart(). */
void Airbag_Init(void);

#endif
