/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Power management hooks of the CPC core. The core expects this header from
 * its port. The owner of the buses, the silabs,ncp driver, implements them.
 */

#ifndef SLI_CPC_PORT_PM_H
#define SLI_CPC_PORT_PM_H

typedef struct sl_cpc_bus sl_cpc_bus_t;

/* Keep the bus usable: the core needs to exchange frames on it */
void sli_cpc_port_pm_runtime_get(const sl_cpc_bus_t *bus);

/* Release the reference taken by sli_cpc_port_pm_runtime_get() */
void sli_cpc_port_pm_runtime_put(const sl_cpc_bus_t *bus);

#endif /* SLI_CPC_PORT_PM_H */
