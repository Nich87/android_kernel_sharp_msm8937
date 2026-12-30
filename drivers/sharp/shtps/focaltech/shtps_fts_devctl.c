/*
 * FocalTech ft8607 TouchScreen driver.
 *
 * Copyright (c) 2016  Focal tech Ltd.
 * Copyright (c) 2016, Sharp. All rights reserved.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/delay.h>
#include <linux/regulator/consumer.h>

#include <sharp/shtps_dev.h>
#include "shtps_fts.h"
#include "shtps_log.h"
#include "shtps_param_extern.h"
#include "shtps_fts_devctl.h"

/* -----------------------------------------------------------------------------------
 */

/* -----------------------------------------------------------------------------------
 */
static int msm_shtps_gpio_setup(int irq, int rst)
{
    int rc = 0;

    rc = gpio_request(rst, "shtps_rst");
    if (rc) {
        pr_err("%s() request gpio failed (rst)\n", __func__);
        return rc;
    }

    return 0;
}

static void msm_shtps_gpio_teardown(int irq, int rst)
{
    gpio_free(rst);
}

/* -----------------------------------------------------------------------------------
 */
int shtps_device_setup(int irq, int rst)
{
	return msm_shtps_gpio_setup(irq, rst);
}
EXPORT_SYMBOL(shtps_device_setup);

void shtps_device_teardown(int irq, int rst)
{
	msm_shtps_gpio_teardown(irq, rst);
}
EXPORT_SYMBOL(shtps_device_teardown);

void shtps_device_reset(int rst)
{
	gpio_set_value(rst, 0);
	mb();
	mdelay(SHTPS_HWRESET_TIME_MS);

	gpio_set_value(rst, 1);
	mb();
	mdelay(SHTPS_HWRESET_AFTER_TIME_MS);
}
EXPORT_SYMBOL(shtps_device_reset);

void shtps_device_poweroff_reset(int rst)
{
	gpio_set_value(rst, 0);
	mb();
	mdelay(SHTPS_HWRESET_TIME_MS);
}
EXPORT_SYMBOL(shtps_device_poweroff_reset);

void shtps_device_sleep(struct device* dev)
{
}
EXPORT_SYMBOL(shtps_device_sleep);

void shtps_device_wakeup(struct device* dev)
{
}
EXPORT_SYMBOL(shtps_device_wakeup);
/* -----------------------------------------------------------------------------------
*/
MODULE_DESCRIPTION("FocalTech fts TouchScreen driver");
MODULE_LICENSE("GPLv2");
