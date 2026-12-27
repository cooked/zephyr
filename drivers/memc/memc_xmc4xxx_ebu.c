/*
 * SPDX-FileCopyrightText: Copyright (c) 2022 Schlumberger
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_xmc4xxx_ebu

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <xmc_ebu.h>
#include <xmc_scu.h>

LOG_MODULE_REGISTER(memc_xmc4xxx_ebu, CONFIG_MEMC_LOG_LEVEL);

#define REGION_COUNT 4

#define CLC_REQUEST_Msk (EBU_CLC_SYNC_Msk | EBU_CLC_DIV2_Msk | EBU_CLC_EBUDIV_Msk)
#define CLC_ACK_Msk     (EBU_CLC_SYNCACK_Msk | EBU_CLC_DIV2ACK_Msk | EBU_CLC_EBUDIVACK_Msk)

/* The acknowledge bits have the same order as the request bits */
#define CLC_ACK_SHIFT (EBU_CLC_SYNCACK_Pos - EBU_CLC_SYNC_Pos)

#define CLC_TIMEOUT_US 100

/* Time with a stable clock that SDRAM devices need before the first command */
#define SDRAM_POWER_UP_US 200

struct memc_xmc4xxx_ebu_region {
	uint8_t index;
	uint32_t addrsel;
	uint32_t busrcon;
	uint32_t busrap;
	uint32_t buswcon;
	uint32_t buswap;
};

struct memc_xmc4xxx_ebu_config {
	XMC_EBU_t *ebu;
	const struct pinctrl_dev_config *pcfg;
	const struct memc_xmc4xxx_ebu_region *regions;
	size_t region_count;
	uint32_t clc;
	uint32_t modcon;
	uint32_t usercon;
	/* One of the regions is a SDRAM */
	bool sdram;
	uint32_t sdrmcon;
	uint32_t sdrmod;
	uint32_t sdrmref;
};

static int memc_xmc4xxx_ebu_init(const struct device *dev)
{
	const struct memc_xmc4xxx_ebu_config *config = dev->config;
	XMC_EBU_t *ebu = config->ebu;
	int ret;

	if ((config->clc & EBU_CLC_SYNC_Msk) == 0U) {
		XMC_SCU_CLOCK_EnableClock(XMC_SCU_CLOCK_EBU);
	}

	/* The external memory is also used by DMA and refreshed while the CPU sleeps */
	SCU_CLK->SLEEPCR |= SCU_CLK_SLEEPCR_EBUCR_Msk;

	XMC_EBU_Enable(ebu);

	ebu->CLC = config->clc;
	if (!WAIT_FOR(((ebu->CLC & CLC_ACK_Msk) >> CLC_ACK_SHIFT) ==
			      (config->clc & CLC_REQUEST_Msk),
		      CLC_TIMEOUT_US, NULL)) {
		LOG_ERR("Clock is not available");
		return -EIO;
	}

	ebu->MODCON = config->modcon;
	ebu->USERCON = config->usercon;

	if (config->sdram) {
		/* Keeps the clock enable signal high. The refresh starts at the end. */
		ebu->SDRMREF = EBU_SDRMREF_SELFREX_Msk;
	}

	for (size_t i = 0U; i < config->region_count; i++) {
		const struct memc_xmc4xxx_ebu_region *region = &config->regions[i];

		ebu->BUS[region->index].RDCON = region->busrcon;
		ebu->BUS[region->index].RDAPR = region->busrap;
		ebu->BUS[region->index].WRCON = region->buswcon;
		ebu->BUS[region->index].WRAPR = region->buswap;
		ebu->ADDRSEL[region->index] = region->addrsel;
	}

	/* The pins only have defined levels when the bus is configured */
	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	if (config->sdram) {
		ebu->SDRMCON = config->sdrmcon;
		k_busy_wait(SDRAM_POWER_UP_US);
		/* Starts the initialization sequence. Later accesses wait for its end. */
		ebu->SDRMOD = config->sdrmod;
		ebu->SDRMREF = config->sdrmref;
	}

	return 0;
}

#define IS_SDRAM(node) DT_ENUM_HAS_VALUE(node, infineon_device_type, sdram)

#define REGION_CONFIG(node)                                                                        \
	{                                                                                          \
		.index = DT_REG_ADDR(node),                                                        \
		.addrsel = (DT_PROP(node, infineon_region_enable) << EBU_ADDRSEL0_REGENAB_Pos) |   \
			   (DT_PROP(node, infineon_alternate_region_enable)                        \
			    << EBU_ADDRSEL0_ALTENAB_Pos) |                                         \
			   (DT_PROP(node, infineon_write_protect) << EBU_ADDRSEL0_WPROT_Pos),      \
		.busrcon =                                                                         \
			DT_PROP(node, infineon_bus_read_config) |                                  \
			(DT_ENUM_IDX(node, infineon_device_type) << EBU_BUSRCON0_AGEN_Pos) |       \
			((DT_ENUM_IDX(node, infineon_port_width) + 1) << EBU_BUSRCON0_PORTW_Pos),  \
		.buswcon = DT_PROP(node, infineon_bus_write_config) |                              \
			   (DT_ENUM_IDX(node, infineon_device_type) << EBU_BUSWCON0_AGEN_Pos),     \
		.busrap = DT_PROP(node, infineon_bus_read_timing),                                 \
		.buswap = DT_PROP(node, infineon_bus_write_timing),                                \
	},

#define REGION_CHECK(node)                                                                         \
	BUILD_ASSERT(DT_REG_ADDR(node) < REGION_COUNT, "Invalid EBU region");                      \
	BUILD_ASSERT(!IS_SDRAM(node) || (DT_INST_NODE_HAS_PROP(0, sdram_control) &&                \
					 DT_INST_NODE_HAS_PROP(0, sdram_operation_mode) &&         \
					 DT_INST_NODE_HAS_PROP(0, sdram_refresh_control)),         \
		     "The settings of the SDRAM are missing");

#define REGION_IS_SDRAM(node) IS_SDRAM(node) ||

DT_INST_FOREACH_CHILD_STATUS_OKAY(0, REGION_CHECK)

PINCTRL_DT_INST_DEFINE(0);

static const struct memc_xmc4xxx_ebu_region memc_xmc4xxx_ebu_regions[] = {
	DT_INST_FOREACH_CHILD_STATUS_OKAY(0, REGION_CONFIG)};

static const struct memc_xmc4xxx_ebu_config memc_xmc4xxx_ebu_config_0 = {
	.ebu = (XMC_EBU_t *)DT_INST_REG_ADDR(0),
	.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(0),
	.regions = memc_xmc4xxx_ebu_regions,
	.region_count = ARRAY_SIZE(memc_xmc4xxx_ebu_regions),
	.clc = DT_INST_PROP(0, clock_config),
	.modcon = DT_INST_PROP(0, modes_config),
	.usercon = DT_INST_PROP(0, gpio_control_config),
	.sdram = DT_INST_FOREACH_CHILD_STATUS_OKAY(0, REGION_IS_SDRAM) false,
	.sdrmcon = DT_INST_PROP_OR(0, sdram_control, 0),
	.sdrmod = DT_INST_PROP_OR(0, sdram_operation_mode, 0),
	.sdrmref = DT_INST_PROP_OR(0, sdram_refresh_control, 0),
};

DEVICE_DT_INST_DEFINE(0, memc_xmc4xxx_ebu_init, NULL, NULL, &memc_xmc4xxx_ebu_config_0, POST_KERNEL,
		      CONFIG_MEMC_INIT_PRIORITY, NULL);
