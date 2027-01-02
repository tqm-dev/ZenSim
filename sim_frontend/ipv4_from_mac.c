/*
 * SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 Takuma Hayashi
 *
 * This file is part of ZenSim.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
 * General Public License as published by the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
 * implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
 * License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License along with this program. If not, see
 * <https://www.gnu.org/licenses/>.
 */

/* The node's IPv4 address from its MAC address (CONFIG_ZEN_SIM_FRONTEND_IPV4_FROM_MAC): 192.0.2.x/24, x the
 * last byte of the MAC address, which renode/run_nodes.sh makes the number of the node + 1
 */

#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>

LOG_MODULE_REGISTER(sim_ipv4, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

static int ipv4_from_mac(void)
{
	struct net_if *iface = net_if_get_default();
	struct net_linkaddr *link = (iface != NULL) ? net_if_get_link_addr(iface) : NULL;
	struct net_in_addr addr = {.s4_addr = {192, 0, 2, 0}};
	const struct net_in_addr mask = {.s4_addr = {255, 255, 255, 0}};

	if ((link == NULL) || (link->len == 0U)) {
		LOG_ERR("no network interface with a MAC address");
		return -ENODEV;
	}

	addr.s4_addr[3] = link->addr[link->len - 1U];
	if (net_if_ipv4_addr_add(iface, &addr, NET_ADDR_MANUAL, 0) == NULL) {
		LOG_ERR("cannot add the address 192.0.2.%u", addr.s4_addr[3]);
		return -ENOMEM;
	}
	net_if_ipv4_set_netmask_by_addr(iface, &addr, &mask);

	return 0;
}

SYS_INIT(ipv4_from_mac, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
