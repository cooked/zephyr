# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(esc_xmc4xxx.c)
zephyr_library_sources_ifdef(CONFIG_ESC_XMC4XXX_EEPROM_STORE esc_xmc4xxx_store.c)
