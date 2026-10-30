// SPDX-License-Identifier: BSD-3-Clause OR GPL-2.0
/**
 * This file is provided under a dual BSD/GPLv2 license.  When using or
 * redistributing this file, you may do so under either license.
 *
 * GPL LICENSE
 * Copyright (c) 2020-2021 Robert Bosch GmbH. All rights reserved.
 *
 * This file is free software licensed under the terms of version 2
 * of the GNU General Public License, available from the file LICENSE-GPL
 * in the main directory of this source tree.
 *
 * BSD LICENSE
 * Copyright (c) 2020-2021 Robert Bosch GmbH. All rights reserved.
 *
 * BSD-3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 **/

#include <linux/firmware.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>
#include <linux/types.h>

#include "smi230.h"
#include "smi230_data_sync.h"
#include "smi230_driver.h"
#include "smi230_log.h"

#define SMI230_MIN_VALUE -32768
#define SMI230_MAX_VALUE 32767

#define SMI230_MAX_ACC_FIFO_BYTES 1024
/*1024 bytes fifo host max 146 data frames*/
#define SMI230_MAX_ACC_FIFO_FRAME 146

static uint8_t fifo_buf[SMI230_MAX_ACC_FIFO_BYTES];
static struct smi230_sensor_data fifo_accel_data[SMI230_MAX_ACC_FIFO_FRAME];
#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
#define SMI_ACC_MAXSAMPLE	5000
#define G_MAX			23920640
struct smi_acc_sample {
	int xyz[3];
	unsigned int tsec;
	unsigned long long tnsec;
};
#endif

struct smi230_client_data {
	struct device *dev;
	struct input_dev *input;
	int IRQ;
	int gpio_pin;
	uint64_t timestamp;
	uint64_t timestamp_old;
#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
	bool read_acc_boot_sample;
	int acc_bufsample_cnt;
	bool acc_buffer_smi230_samples;
	bool acc_enable;
	struct kmem_cache *smi_acc_cachepool;
	struct smi_acc_sample *smi230_acc_samplist[SMI_ACC_MAXSAMPLE];
	int max_buffer_time;
	struct input_dev *accbuf_dev;
	int report_evt_cnt;
	struct mutex acc_sensor_buff;
#endif
};

static struct smi230_dev *p_smi230_dev;
static struct smi230_anymotion_cfg anymotion_cfg;
static struct smi230_orient_cfg orientation_cfg;
static struct smi230_no_motion_cfg no_motion_cfg;
static struct smi230_high_g_cfg high_g_cfg;
static struct smi230_low_g_cfg low_g_cfg;
static struct smi230_int_cfg int_config;

#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
static void smi230_check_acc_enable_flag(struct smi230_client_data *client_data,
		unsigned long data)
{
	if (data == 0)
		client_data->acc_enable = true;
	else
		client_data->acc_enable = false;
}
#else
static void smi230_check_acc_enable_flag(struct smi230_client_data *client_data,
		unsigned long data)
{

}
#endif

/* forward declaration */
static int smi230_acc_configuration(struct smi230_dev *p_smi230_dev);

static ssize_t smi230_acc_reg_dump(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	uint8_t data = 0;
	int err = 0;
	int i;

	for (i = 0; i <= 0x7e; i++) {
		err = smi230_acc_get_regs(i, &data, 1, p_smi230_dev);
		if (err) {
			PERR("falied");
			return err;
		}
		printk("0x%x = 0x%x", i, data);
		if (i % 15 == 0)
			printk("\n");
	}

	return 0;
}

static ssize_t smi230_acc_show_chip_id(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	uint8_t chip_id[2] = { 0 };
	int err = 0;

	err = smi230_acc_get_regs(SMI230_ACCEL_CHIP_ID_REG, chip_id, 2,
				  p_smi230_dev);
	if (err) {
		PERR("falied");
		return err;
	}
	return snprintf(buf, PAGE_SIZE, "chip_id=0x%x rev_id=0x%x\n",
			chip_id[0], chip_id[1]);
}

static ssize_t smi230_acc_show_fifo_wm(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	int err;
	uint16_t fifo_wm;

	err = smi230_acc_get_fifo_wm(&fifo_wm, p_smi230_dev);
	if (err) {
		PERR("read failed");
		return err;
	}
	return snprintf(buf, PAGE_SIZE, "fifo water mark is %u\n", fifo_wm);
}

static ssize_t smi230_acc_store_fifo_wm(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	int err = 0;
	uint16_t fifo_wm;

	err = kstrtou16(buf, 10, &fifo_wm);
	if (err) {
		PERR("invalid params");
		return err;
	}

	err = smi230_acc_set_fifo_wm(fifo_wm, p_smi230_dev);

	if (err != SMI230_OK) {
		PERR("set fifo wm faild");
		return err;
	}
	p_smi230_dev->accel_cfg.fifo_wm = fifo_wm;
	PDEBUG("set fifo wm to %u", fifo_wm);

	return count;
}

static ssize_t smi230_acc_show_acc_pwr_cfg(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	int err;

	err = smi230_acc_get_power_mode(p_smi230_dev);
	if (err) {
		PERR("read failed");
		return err;
	}
	return scnprintf(buf, PAGE_SIZE, "%x (0:active 3:suspend)\n",
			p_smi230_dev->accel_cfg.power);
}

#ifdef CONFIG_SMI230_DATA_SYNC
/* Remember the last configured data-sync mode so it can be re-applied after a
 * suspend/re-activate cycle. A plain power-mode change puts the accelerometer
 * back into normal mode and leaves the sync engine disarmed.
 */
static struct smi230_data_sync_cfg current_data_sync_cfg = {
	.mode = SMI230_ACCEL_DATA_SYNC_MODE_OFF
};
#endif

static ssize_t smi230_acc_store_acc_pwr_cfg(struct device *dev,
					    struct device_attribute *attr,
					    const char *buf, size_t count)
{
	int err = 0;
	unsigned long pwr_cfg;

	struct smi230_client_data *client_data = dev_get_drvdata(dev);

	err = kstrtoul(buf, 10, &pwr_cfg);
	if (err)
		return err;

	smi230_check_acc_enable_flag(client_data, pwr_cfg);
	mutex_lock(&interrupt_handling_lock);
	if (pwr_cfg == 3) {
		p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
		err = smi230_acc_set_power_mode(p_smi230_dev);
	} else if (pwr_cfg == 0) {
		p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_ACTIVE;
		err = smi230_acc_set_power_mode(p_smi230_dev);
		/* Only the watermark FIFO path needs a re-activation flush:
		 * clear any stale/overflowed FIFO content left from before the
		 * suspend so the accelerometer starts from an empty buffer and
		 * a clean watermark edge is generated on re-activation. In
		 * FIFO-full and data-sync modes this flush is unnecessary and
		 * delays/suppresses the first interrupt after re-activation.
		 */
		if (err == 0 && IS_ENABLED(CONFIG_SMI230_ACC_FIFO_WM))
			err = smi230_acc_fifo_reset(p_smi230_dev);

		client_data->timestamp_old = ktime_get_boottime_ns();
#ifdef CONFIG_SMI230_DATA_SYNC
		/* Re-arm the data-sync engine after re-activation. The power
		 * mode change above puts the accelerometer back into normal
		 * mode, so without re-applying the sync configuration
		 * smi230_get_synchronized_data() keeps failing and no events
		 * are produced even though the interrupt still fires.
		 */
		if (err == 0 && current_data_sync_cfg.mode !=
					SMI230_ACCEL_DATA_SYNC_MODE_OFF)
			err = smi230_configure_data_synchronization(
				current_data_sync_cfg, p_smi230_dev);
#endif
	} else {
		PERR("invalid param");
		err = -EINVAL;

	}

	PINFO("set power cfg to %ld, err %d", pwr_cfg, err);

	if (err) {
		PERR("failed");
		mutex_unlock(&interrupt_handling_lock);
		return err;
	}
	mutex_unlock(&interrupt_handling_lock);
	return count;
}

static ssize_t smi230_acc_show_acc_value(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	int err;
	struct smi230_sensor_data data = { 0 };

	err = smi230_acc_get_data(&data, p_smi230_dev);
	if (err < 0)
		return err;
	return scnprintf(buf, PAGE_SIZE, "%hd %hd %hd\n", data.x, data.y,
			data.z);
}

static ssize_t smi230_acc_show_driver_version(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "Driver version: %s\n", DRIVER_VERSION);
}

#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
static int smi_acc_read_bootsampl(struct smi230_client_data *client_data,
		unsigned long enable_read)
{
	int i = 0;

	client_data->acc_buffer_smi230_samples = false;

	if (enable_read) {
		for (i = 0; i < client_data->acc_bufsample_cnt; i++) {
			PDEBUG("acc=%d,x=%d,y=%d,z=%d,sec=%d,ns=%lld\n",
				i, client_data->smi230_acc_samplist[i]->xyz[0],
				client_data->smi230_acc_samplist[i]->xyz[1],
				client_data->smi230_acc_samplist[i]->xyz[2],
				client_data->smi230_acc_samplist[i]->tsec,
				client_data->smi230_acc_samplist[i]->tnsec);
			input_report_abs(client_data->accbuf_dev, ABS_X,
				client_data->smi230_acc_samplist[i]->xyz[0]);
			input_report_abs(client_data->accbuf_dev, ABS_Y,
				client_data->smi230_acc_samplist[i]->xyz[1]);
			input_report_abs(client_data->accbuf_dev, ABS_Z,
				client_data->smi230_acc_samplist[i]->xyz[2]);
			input_report_abs(client_data->accbuf_dev, ABS_RX,
				client_data->smi230_acc_samplist[i]->tsec);
			input_report_abs(client_data->accbuf_dev, ABS_RY,
				client_data->smi230_acc_samplist[i]->tnsec);
			input_sync(client_data->accbuf_dev);
		}
	} else {
		/* clean up */
		if (client_data->acc_bufsample_cnt != 0) {
			for (i = 0; i < SMI_ACC_MAXSAMPLE; i++)
				kmem_cache_free(client_data->smi_acc_cachepool,
					client_data->smi230_acc_samplist[i]);
			kmem_cache_destroy(client_data->smi_acc_cachepool);
			client_data->acc_bufsample_cnt = 0;
		}

	}
	/*SYN_CONFIG indicates end of data*/
	input_event(client_data->accbuf_dev, EV_SYN, SYN_CONFIG, 0xFFFFFFFF);
	input_sync(client_data->accbuf_dev);
	PDEBUG("smi230: End of acc samples bufsample_cnt=%d\n",
			client_data->acc_bufsample_cnt);
	return 0;
}
static ssize_t read_acc_boot_sample_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	struct smi230_client_data *client_data = dev_get_drvdata(dev);

	return scnprintf(buf, 16, "%u\n",
			client_data->read_acc_boot_sample);
}
static ssize_t read_acc_boot_sample_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	int err;

	struct smi230_client_data *client_data = dev_get_drvdata(dev);

	unsigned long enable = 0;

	err = kstrtoul(buf, 10, &enable);
	if (err)
		return err;
	if (enable > 1) {
		PERR("Invalid value of input, input=%ld\n", enable);
		return -EINVAL;
	}
	mutex_lock(&client_data->acc_sensor_buff);
	err = smi_acc_read_bootsampl(client_data, enable);
	mutex_unlock(&client_data->acc_sensor_buff);
	if (err)
		return err;

	client_data->read_acc_boot_sample = enable;
	return count;
}
#endif

#ifdef CONFIG_SMI230_DATA_SYNC
static ssize_t smi230_acc_show_sync_data(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int err;

	struct smi230_sensor_data accel_data;
	struct smi230_sensor_data gyro_data;

	err = smi230_get_synchronized_data(&accel_data, &gyro_data, p_smi230_dev);
	if (err != SMI230_OK)
		return err;

	return snprintf(buf, PAGE_SIZE, "acc: %hd %hd %hd gyro: %hd %hd %hd\n",
			accel_data.x, accel_data.y, accel_data.z,
			gyro_data.x, gyro_data.y, gyro_data.z
			);
}

static ssize_t smi230_acc_store_datasync_odr(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	int err = 0, odr;
	struct smi230_data_sync_cfg sync_cfg;

	err = kstrtoint(buf, 10, &odr);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (odr) {
	case 2000:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_2000HZ;
		break;
	case 1000:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_1000HZ;
		break;
	case 400:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_400HZ;
		break;
	case 200:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_200HZ;
		break;
	case 100:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_100HZ;
		break;
	case 0:
		sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_OFF;
		break;
	default:
		PERR("ODR not supported");
		return count;
	}

	err = smi230_configure_data_synchronization(sync_cfg, p_smi230_dev);

	PDEBUG("set ODR to %d, err %d", odr, err);

	if (err) {
		PERR("setting datasync ODR failed");
		return err;
	}
	current_data_sync_cfg = sync_cfg;
	return count;
}
#else
static ssize_t smi230_acc_show_odr(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	int err, odr = 0;

	err = smi230_acc_get_meas_conf(p_smi230_dev);
	if (err) {
		PERR("read ODR failed");
		return err;
	}

	switch (p_smi230_dev->accel_cfg.odr) {
	case SMI230_ACCEL_ODR_12_5_HZ:
		odr = 12;
		break;
	case SMI230_ACCEL_ODR_25_HZ:
		odr = 25;
		break;
	case SMI230_ACCEL_ODR_50_HZ:
		odr = 50;
		break;
	case SMI230_ACCEL_ODR_100_HZ:
		odr = 100;
		break;
	case SMI230_ACCEL_ODR_200_HZ:
		odr = 200;
		break;
	case SMI230_ACCEL_ODR_400_HZ:
		odr = 400;
		break;
	case SMI230_ACCEL_ODR_800_HZ:
		odr = 800;
		break;
	case SMI230_ACCEL_ODR_1600_HZ:
		odr = 1600;
		break;
	default:
		PERR("Wrong ODR read");
	}
	if (odr == 12)
		return snprintf(buf, PAGE_SIZE, "%s\n", "12.5");
	else
		return snprintf(buf, PAGE_SIZE, "%d\n", odr);
}

static ssize_t smi230_acc_store_odr(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0;
	int odr;

	err = kstrtoint(buf, 10, &odr);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (odr) {
	case 12:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_12_5_HZ;
		break;
	case 25:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_25_HZ;
		break;
	case 50:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_50_HZ;
		break;
	case 100:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_100_HZ;
		break;
	case 200:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_200_HZ;
		break;
	case 400:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_400_HZ;
		break;
	case 800:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_800_HZ;
		break;
	case 1600:
		p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_1600_HZ;
		break;
	default:
		PERR("ODR not supported");
		return count;
	}

	err |= smi230_acc_set_meas_conf(p_smi230_dev);

	PDEBUG("set ODR to %d, err %d", odr, err);

	if (err) {
		PERR("setting ODR failed");
		return err;
	}
	return count;
}
#endif

static ssize_t smi230_acc_show_bw(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	int err;

	err = smi230_acc_get_meas_conf(p_smi230_dev);
	if (err) {
		PERR("read BW failed");
		return err;
	}

	switch (p_smi230_dev->accel_cfg.bw) {
	case SMI230_ACCEL_BW_OSR2:
		return snprintf(buf, PAGE_SIZE, "%s\n", "osr2");
	case SMI230_ACCEL_BW_OSR4:
		return snprintf(buf, PAGE_SIZE, "%s\n", "osr4");
	case SMI230_ACCEL_BW_NORMAL:
		return snprintf(buf, PAGE_SIZE, "%s\n", "normal");
	default:
		return snprintf(buf, PAGE_SIZE, "%s\n", "error");
	}
}

static ssize_t smi230_acc_store_bw(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int err = 0;

	if(strncmp(buf, "normal", 6) == 0)
		p_smi230_dev->accel_cfg.bw = SMI230_ACCEL_BW_NORMAL;
	else if(strncmp(buf, "osr2", 4) == 0)
		p_smi230_dev->accel_cfg.bw = SMI230_ACCEL_BW_OSR2;
	else if(strncmp(buf, "osr4", 4) == 0)
		p_smi230_dev->accel_cfg.bw = SMI230_ACCEL_BW_OSR4;
	else {
		PERR("invalid params");
		return count;
	}

	err |= smi230_acc_set_meas_conf(p_smi230_dev);

	PDEBUG("set bw to %s, err %d", buf, err);

	if (err) {
		PERR("setting BW failed");
		return err;
	}
	return count;
}

static ssize_t smi230_acc_show_range(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int err, range = 0;

	err = smi230_acc_get_meas_conf(p_smi230_dev);
	if (err) {
		PERR("read range failed");
		return err;
	}

	switch (p_smi230_dev->accel_cfg.range) {
	case SMI230_ACCEL_RANGE_2G:
		range = 2;
		break;
	case SMI230_ACCEL_RANGE_4G:
		range = 4;
		break;
	case SMI230_ACCEL_RANGE_8G:
		range = 8;
		break;
	case SMI230_ACCEL_RANGE_16G:
		range = 16;
		break;
	default:
		PERR("wrong range read");
	}
	return snprintf(buf, PAGE_SIZE, "%d\n", range);
}

static ssize_t smi230_acc_store_range(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int err = 0, range;
	uint8_t data, range_reg_val;

	err = kstrtoint(buf, 10, &range);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (range) {
	case 2:
		p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_2G;
		break;
	case 4:
		p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_4G;
		break;
	case 8:
		p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_8G;
		break;
	case 16:
		p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_16G;
		break;
	default:
		PERR("range not supported");
		return count;
	}

	mutex_lock(&interrupt_handling_lock);
	err = smi230_acc_set_meas_conf(p_smi230_dev);
	if (err) {
		PERR("setting range failed");
		mutex_unlock(&interrupt_handling_lock);
		return err;
	}
	msleep(1);
	err = smi230_acc_get_regs(SMI230_ACCEL_RANGE_REG, &data, 1,
				  p_smi230_dev);
	if (err) {
		PERR("read back range failed");
		mutex_unlock(&interrupt_handling_lock);
		return err;
	}
	range_reg_val = data & SMI230_ACCEL_RANGE_MASK;
	if (range_reg_val != p_smi230_dev->accel_cfg.range) {
		msleep(1);
		err = smi230_acc_set_meas_conf(p_smi230_dev);
		if (err) {
			PERR("setting range failed");
			mutex_unlock(&interrupt_handling_lock);
			return err;
		}
		msleep(1);
		err = smi230_acc_get_regs(SMI230_ACCEL_RANGE_REG, &data, 1,
					  p_smi230_dev);
		if (err) {
			PERR("read back range failed");
			mutex_unlock(&interrupt_handling_lock);
			return err;
		}
		range_reg_val = data & SMI230_ACCEL_RANGE_MASK;
	}
	mutex_unlock(&interrupt_handling_lock);

	if (range_reg_val == p_smi230_dev->accel_cfg.range)
		PDEBUG("successfully set range to %d", range);
	else {
		PDEBUG("set range to %d failed. reg_val %d", range,
		       range_reg_val);
		return -1;
	}
	return count;
}

static ssize_t smi230_acc_show_sensor_temperature(struct device *dev,
						  struct device_attribute *attr,
						  char *buf)
{
	int err;
	int32_t sensor_temp;

	mutex_lock(&interrupt_handling_lock);
	err = smi230_acc_get_sensor_temperature(p_smi230_dev, &sensor_temp);
	mutex_unlock(&interrupt_handling_lock);
	if (err != SMI230_OK)
		return err;

	return scnprintf(buf, PAGE_SIZE, "temperature: %d\n", sensor_temp);
}

static ssize_t smi230_acc_store_fifo_reset(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	int err = 0;

	if(strncmp(buf, "reset", 5) == 0)
		err = smi230_acc_fifo_reset(p_smi230_dev);
	else {
		PDEBUG("error");
		return count;
	}

	if (err) {
		PERR("failed");
		return err;
	}
	PDEBUG("fifo reseted");

	return count;
}

static ssize_t smi230_acc_anymotion_enable_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (enable) {
	case 0:
		anymotion_cfg.enable = 0x0;
		PINFO("disable anymotion int");
		break;
	case 1:
		anymotion_cfg.enable = 0x1;
		PINFO("enable anymotion int");
		break;
	default:
		PERR("params not supported");
		return count;
	}

	err = smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("set anymotion config failed");
	}

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_ANYMOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_ANYMOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set anymotion interrupt failed");
	}

	return count;
}

static ssize_t
smi230_acc_anymotion_threshold_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int err = 0, thr;

	err = kstrtoint(buf, 10, &thr);
	if (err) {
		PERR("invalid params");
		return err;
	}

	anymotion_cfg.threshold = thr;

	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_anymotion_duration_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, duration;

	err = kstrtoint(buf, 10, &duration);
	if (err) {
		PERR("invalid params");
		return err;
	}

	anymotion_cfg.duration = duration;

	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_anymotion_x_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, x_enable;

	err = kstrtoint(buf, 10, &x_enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (x_enable) {
	case 0:
		anymotion_cfg.x_en = 0x0;
		break;
	case 1:
		anymotion_cfg.x_en = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_anymotion_y_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, y_enable;

	err = kstrtoint(buf, 10, &y_enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (y_enable) {
	case 0:
		anymotion_cfg.y_en = 0x0;
		break;
	case 1:
		anymotion_cfg.y_en = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_anymotion_z_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, z_enable;

	err = kstrtoint(buf, 10, &z_enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (z_enable) {
	case 0:
		anymotion_cfg.z_en = 0x0;
		break;
	case 1:
		anymotion_cfg.z_en = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_enable_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (enable) {
	case 0:
		high_g_cfg.enable = 0x0;
		PINFO("disabled high_g int");
		break;
	case 1:
		high_g_cfg.enable = 0x1;
		PINFO("enabled high_g int");
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_HIGH_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_HIGH_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("setting high_g interrupt failed");
	}

	return count;
}

static ssize_t smi230_acc_high_g_threshold_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	int err = 0, thr;

	err = kstrtoint(buf, 10, &thr);
	if (err) {
		PERR("invalid params");
		return err;
	}

	high_g_cfg.threshold = thr;

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_hysteresis_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	int err = 0, hyst;

	err = kstrtoint(buf, 10, &hyst);
	if (err) {
		PERR("invalid params");
		return err;
	}

	high_g_cfg.hysteresis = hyst;

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_select_x_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (enable) {
	case 0:
		high_g_cfg.select_x = 0x0;
		break;
	case 1:
		high_g_cfg.select_x = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_select_y_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (enable) {
	case 0:
		high_g_cfg.select_y = 0x0;
		break;
	case 1:
		high_g_cfg.select_y = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_select_z_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("invalid params");
		return err;
	}

	switch (enable) {
	case 0:
		high_g_cfg.select_z = 0x0;
		break;
	case 1:
		high_g_cfg.select_z = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_high_g_duration_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	int err = 0, dur;

	err = kstrtoint(buf, 10, &dur);
	if (err) {
		PERR("invalid params");
		return err;
	}

	high_g_cfg.duration = dur;

	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_low_g_enable_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		low_g_cfg.enable = 0x0;
		PINFO("disabled low_g int");
		break;
	case 1:
		low_g_cfg.enable = 0x1;
		PINFO("enabled low_g int");
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_low_g_config(&low_g_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_LOW_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_LOW_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set low-g interrupt failed");
	}

	return count;
}

static ssize_t smi230_acc_low_g_threshold_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	int err = 0, thr;

	err = kstrtoint(buf, 10, &thr);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	low_g_cfg.threshold = thr;

	smi230_set_low_g_config(&low_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_low_g_hysteresis_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	int err = 0, hyst;

	err = kstrtoint(buf, 10, &hyst);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	low_g_cfg.hysteresis = hyst;

	smi230_set_low_g_config(&low_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_low_g_duration_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t count)
{
	int err = 0, dur;

	err = kstrtoint(buf, 10, &dur);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	low_g_cfg.duration = dur;

	smi230_set_low_g_config(&low_g_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_orientation_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		orientation_cfg.enable = 0x0;
		PINFO("disabled orientation int");
		break;
	case 1:
		orientation_cfg.enable = 0x1;
		PINFO("enabled orientation int");
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_ORIENT_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_ORIENT_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set orientation interrupt failed");
	}

	return count;
}

static ssize_t smi230_acc_orientation_ud_en_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		orientation_cfg.ud_en = 0x0;
		break;
	case 1:
		orientation_cfg.ud_en = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_orientation_mode_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	int err = 0, mode;

	err = kstrtoint(buf, 10, &mode);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (mode) {
	case 0:
		orientation_cfg.mode = 0x0;
		break;
	case 1:
		orientation_cfg.mode = 0x1;
		break;
	case 2:
		orientation_cfg.mode = 0x2;
		break;
	case 3:
		orientation_cfg.mode = 0x3;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_orientation_blocking_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int err = 0, mode;

	err = kstrtoint(buf, 10, &mode);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (mode) {
	case 0:
		orientation_cfg.blocking = 0x0;
		break;
	case 1:
		orientation_cfg.blocking = 0x1;
		break;
	case 2:
		orientation_cfg.blocking = 0x2;
		break;
	case 3:
		orientation_cfg.blocking = 0x3;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_orientation_theta_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	int err = 0, theta;

	err = kstrtoint(buf, 10, &theta);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	orientation_cfg.theta = theta;

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_orientation_hysteresis_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	int err = 0, hyst;

	err = kstrtoint(buf, 10, &hyst);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	orientation_cfg.hysteresis = hyst;

	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_no_motion_enable_store(struct device *dev,
						 struct device_attribute *attr,
						 const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		no_motion_cfg.enable = 0x0;
		PINFO("disabled no motion int");
		break;
	case 1:
		no_motion_cfg.enable = 0x1;
		PINFO("enabled no motion int");
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1)) {
		int_config.accel_int_config_1.int_type =
			SMI230_ACCEL_NO_MOTION_INT;
		err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
						 p_smi230_dev);
	} else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2)) {
		int_config.accel_int_config_2.int_type =
			SMI230_ACCEL_NO_MOTION_INT;
		err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
						 p_smi230_dev);
	}

	if (err != SMI230_OK) {
		PERR("set no_motion interrupt failed");
	}

	return count;
}

static ssize_t
smi230_acc_no_motion_select_x_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		no_motion_cfg.select_x = 0x0;
		break;
	case 1:
		no_motion_cfg.select_x = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_no_motion_select_y_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		no_motion_cfg.select_y = 0x0;
		break;
	case 1:
		no_motion_cfg.select_y = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_no_motion_select_z_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, enable;

	err = kstrtoint(buf, 10, &enable);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	switch (enable) {
	case 0:
		no_motion_cfg.select_z = 0x0;
		break;
	case 1:
		no_motion_cfg.select_z = 0x1;
		break;
	default:
		PERR("params not supported");
		return count;
	}

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_no_motion_threshold_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int err = 0, thr;

	err = kstrtoint(buf, 10, &thr);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	no_motion_cfg.threshold = thr;

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	return count;
}

static ssize_t
smi230_acc_no_motion_duration_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int err = 0, dur;

	err = kstrtoint(buf, 10, &dur);
	if (err) {
		PERR("ivalid params");
		return err;
	}

	no_motion_cfg.duration = dur;

	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

	return count;
}

static ssize_t smi230_acc_show_self_test(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	int err, rslt;

	mutex_lock(&interrupt_handling_lock);
	smi230_acc_get_power_mode(p_smi230_dev);
	if (p_smi230_dev->accel_cfg.power != 0x00) {
		mutex_unlock(&interrupt_handling_lock);
		return snprintf(buf, PAGE_SIZE,
				"acc disabled, enable it firstly\n");
	}

	rslt = smi230_acc_perform_selftest(p_smi230_dev);
	err = smi230_acc_configuration(p_smi230_dev);
	if (err != SMI230_OK) {
		dev_err(dev, "Sensor initialization failed.\n");
		mutex_unlock(&interrupt_handling_lock);
		return -EIO;
	}

	mutex_unlock(&interrupt_handling_lock);
	if (rslt != SMI230_OK)
		return scnprintf(buf, PAGE_SIZE, "self test failure\n");
	else
		return scnprintf(buf, PAGE_SIZE, "self test success\n");
}

static DEVICE_ATTR(regs_dump, S_IRUGO, smi230_acc_reg_dump, NULL);
static DEVICE_ATTR(chip_id, S_IRUGO, smi230_acc_show_chip_id, NULL);
static DEVICE_ATTR(fifo_wm, S_IRUGO | S_IWUSR | S_IWGRP,
		   smi230_acc_show_fifo_wm, smi230_acc_store_fifo_wm);
static DEVICE_ATTR(pwr_cfg, S_IRUGO | S_IWUSR | S_IWGRP,
		   smi230_acc_show_acc_pwr_cfg, smi230_acc_store_acc_pwr_cfg);
static DEVICE_ATTR(bw, S_IRUGO | S_IWUSR | S_IWGRP, smi230_acc_show_bw,
		   smi230_acc_store_bw);
static DEVICE_ATTR(range, S_IRUGO | S_IWUSR | S_IWGRP, smi230_acc_show_range,
		   smi230_acc_store_range);
#ifdef CONFIG_SMI230_DATA_SYNC
static DEVICE_ATTR(data_sync, S_IRUGO, smi230_acc_show_sync_data, NULL);
static DEVICE_ATTR(datasync_odr, S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_store_datasync_odr);
#else
static DEVICE_ATTR(odr, S_IRUGO | S_IWUSR | S_IWGRP, smi230_acc_show_odr,
		   smi230_acc_store_odr);
#endif
static DEVICE_ATTR(acc_value, S_IRUGO, smi230_acc_show_acc_value, NULL);
static DEVICE_ATTR(fifo_reset, S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_store_fifo_reset);
static DEVICE_ATTR(temperature, S_IRUGO, smi230_acc_show_sensor_temperature, NULL);
static DEVICE_ATTR(self_test, S_IRUGO, smi230_acc_show_self_test, NULL);
static DEVICE_ATTR(driver_version, S_IRUGO, smi230_acc_show_driver_version,
		   NULL);

static DEVICE_ATTR(anymotion_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_enable_store);
static DEVICE_ATTR(anymotion_threshold, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_threshold_store);
static DEVICE_ATTR(anymotion_duration, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_duration_store);
static DEVICE_ATTR(anymotion_x_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_x_enable_store);
static DEVICE_ATTR(anymotion_y_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_y_enable_store);
static DEVICE_ATTR(anymotion_z_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_anymotion_z_enable_store);

static DEVICE_ATTR(high_g_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_enable_store);
static DEVICE_ATTR(high_g_threshold, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_threshold_store);
static DEVICE_ATTR(high_g_hysteresis, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_hysteresis_store);
static DEVICE_ATTR(high_g_select_x, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_select_x_store);
static DEVICE_ATTR(high_g_select_y, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_select_y_store);
static DEVICE_ATTR(high_g_select_z, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_select_z_store);
static DEVICE_ATTR(high_g_duration, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_high_g_duration_store);

static DEVICE_ATTR(low_g_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_low_g_enable_store);
static DEVICE_ATTR(low_g_threshold, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_low_g_threshold_store);
static DEVICE_ATTR(low_g_hysteresis, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_low_g_hysteresis_store);
static DEVICE_ATTR(low_g_duration, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_low_g_duration_store);

static DEVICE_ATTR(orientation_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_enable_store);
static DEVICE_ATTR(orientation_ud_en, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_ud_en_store);
static DEVICE_ATTR(orientation_mode, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_mode_store);
static DEVICE_ATTR(orientation_blocking, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_blocking_store);
static DEVICE_ATTR(orientation_theta, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_theta_store);
static DEVICE_ATTR(orientation_hysteresis, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_orientation_hysteresis_store);

static DEVICE_ATTR(no_motion_enable, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_enable_store);
static DEVICE_ATTR(no_motion_select_x, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_select_x_store);
static DEVICE_ATTR(no_motion_select_y, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_select_y_store);
static DEVICE_ATTR(no_motion_select_z, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_select_z_store);
static DEVICE_ATTR(no_motion_threshold, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_threshold_store);
static DEVICE_ATTR(no_motion_duration, S_IRUGO | S_IWUSR | S_IWGRP, NULL,
		   smi230_acc_no_motion_duration_store);

#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
static DEVICE_ATTR_RW(read_acc_boot_sample);
#endif

static struct attribute *smi230_attributes[] = {
	&dev_attr_regs_dump.attr,
	&dev_attr_chip_id.attr,
	&dev_attr_fifo_wm.attr,
	&dev_attr_pwr_cfg.attr,
	&dev_attr_bw.attr,
	&dev_attr_range.attr,
#ifdef CONFIG_SMI230_DATA_SYNC
	&dev_attr_data_sync.attr,
	&dev_attr_datasync_odr.attr,
#else
	&dev_attr_odr.attr,
#endif
	&dev_attr_acc_value.attr,
	&dev_attr_fifo_reset.attr,
	&dev_attr_temperature.attr,
	&dev_attr_self_test.attr,
	&dev_attr_anymotion_enable.attr,
	&dev_attr_anymotion_threshold.attr,
	&dev_attr_anymotion_duration.attr,
	&dev_attr_anymotion_x_enable.attr,
	&dev_attr_anymotion_y_enable.attr,
	&dev_attr_anymotion_z_enable.attr,
	&dev_attr_high_g_enable.attr,
	&dev_attr_high_g_threshold.attr,
	&dev_attr_high_g_hysteresis.attr,
	&dev_attr_high_g_select_x.attr,
	&dev_attr_high_g_select_y.attr,
	&dev_attr_high_g_select_z.attr,
	&dev_attr_high_g_duration.attr,
	&dev_attr_low_g_enable.attr,
	&dev_attr_low_g_threshold.attr,
	&dev_attr_low_g_hysteresis.attr,
	&dev_attr_low_g_duration.attr,
	&dev_attr_orientation_enable.attr,
	&dev_attr_orientation_ud_en.attr,
	&dev_attr_orientation_mode.attr,
	&dev_attr_orientation_blocking.attr,
	&dev_attr_orientation_theta.attr,
	&dev_attr_orientation_hysteresis.attr,
	&dev_attr_no_motion_enable.attr,
	&dev_attr_no_motion_select_x.attr,
	&dev_attr_no_motion_select_y.attr,
	&dev_attr_no_motion_select_z.attr,
	&dev_attr_no_motion_threshold.attr,
	&dev_attr_no_motion_duration.attr,
	&dev_attr_driver_version.attr,
#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
	&dev_attr_read_acc_boot_sample.attr,
#endif
	NULL
};

static struct attribute_group smi230_attribute_group = {
	.attrs = smi230_attributes
};

static int smi230_input_init(struct smi230_client_data *client_data)
{
	int err = 0;
	struct input_dev *dev = input_allocate_device();

	if (dev == NULL)
		return -ENOMEM;

	dev->id.bustype = BUS_I2C;
	dev->name = SENSOR_ACC_NAME;
	input_set_drvdata(dev, client_data);
	client_data->input = dev;

	input_set_capability(dev, EV_MSC, MSC_RAW);
	input_set_capability(dev, EV_MSC, MSC_GESTURE);
	input_set_capability(dev, EV_MSC, MSC_TIMESTAMP);
	input_set_abs_params(dev, ABS_X, SMI230_MIN_VALUE, SMI230_MAX_VALUE, 0,
			     0);
	input_set_abs_params(dev, ABS_Y, SMI230_MIN_VALUE, SMI230_MAX_VALUE, 0,
			     0);
	input_set_abs_params(dev, ABS_Z, SMI230_MIN_VALUE, SMI230_MAX_VALUE, 0,
			     0);

	err = input_register_device(dev);
	if (err)
		input_free_device(dev);
	return err;
}

#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
static void store_acc_boot_sample(struct smi230_client_data *client_data,
		int x, int y, int z, struct timespec64 ts)
{
	int err = 0;

	if (!client_data->acc_buffer_smi230_samples)
		return;
	mutex_lock(&client_data->acc_sensor_buff);
	if (ts.tv_sec <  client_data->max_buffer_time) {
		if (client_data->acc_bufsample_cnt < SMI_ACC_MAXSAMPLE) {
			client_data->smi230_acc_samplist[client_data
				->acc_bufsample_cnt]->xyz[0] = x;
			client_data->smi230_acc_samplist[client_data
				->acc_bufsample_cnt]->xyz[1] = y;
			client_data->smi230_acc_samplist[client_data
				->acc_bufsample_cnt]->xyz[2] = z;
			client_data->smi230_acc_samplist[client_data
				->acc_bufsample_cnt]->tsec = ts.tv_sec;
			client_data->smi230_acc_samplist[client_data
				->acc_bufsample_cnt]->tnsec = ts.tv_nsec;
			client_data->acc_bufsample_cnt++;
		}
	} else {
		PINFO("smi230: End of ACC buffering %d\n",
				client_data->acc_bufsample_cnt);
		client_data->acc_buffer_smi230_samples = false;
		if (!client_data->acc_enable) {
			/*set accel power mode */
			p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
			err |= smi230_acc_set_power_mode(p_smi230_dev);
			if (err != SMI230_OK)
				PERR("set power mode failed");
		}
	}
	mutex_unlock(&client_data->acc_sensor_buff);
}
#else
static void store_acc_boot_sample(struct smi230_client_data *client_data,
		int x, int y, int z, struct timespec64 ts)
{
}
#endif
#ifdef CONFIG_ENABLE_SMI230_ACC_GYRO_BUFFERING
static int smi230_acc_early_buff_init(struct smi230_client_data *client_data)
{
	int i, err;

	client_data->acc_bufsample_cnt = 0;
	client_data->report_evt_cnt = 5;
	client_data->max_buffer_time = 40;

	client_data->smi_acc_cachepool = kmem_cache_create("acc_sensor_sample",
			sizeof(struct smi_acc_sample),
			0,
			SLAB_HWCACHE_ALIGN, NULL);
	if (!client_data->smi_acc_cachepool) {
		PERR("smi_acc_cachepool cache create failed\n");
		err = -ENOMEM;
		return err;
	}
	for (i = 0; i < SMI_ACC_MAXSAMPLE; i++) {
		client_data->smi230_acc_samplist[i] =
			kmem_cache_alloc(client_data->smi_acc_cachepool,
					GFP_KERNEL);
		if (!client_data->smi230_acc_samplist[i]) {
			err = -ENOMEM;
			goto clean_exit1;
		}
	}

	client_data->accbuf_dev = input_allocate_device();
	if (!client_data->accbuf_dev) {
		err = -ENOMEM;
		PERR("input device allocation failed\n");
		goto clean_exit1;
	}
	client_data->accbuf_dev->name = "smi230_accbuf";
	client_data->accbuf_dev->id.bustype = BUS_I2C;
	input_set_events_per_packet(client_data->accbuf_dev,
			client_data->report_evt_cnt * SMI_ACC_MAXSAMPLE);
	set_bit(EV_ABS, client_data->accbuf_dev->evbit);
	input_set_abs_params(client_data->accbuf_dev, ABS_X,
			-G_MAX, G_MAX, 0, 0);
	input_set_abs_params(client_data->accbuf_dev, ABS_Y,
			-G_MAX, G_MAX, 0, 0);
	input_set_abs_params(client_data->accbuf_dev, ABS_Z,
			-G_MAX, G_MAX, 0, 0);
	input_set_abs_params(client_data->accbuf_dev, ABS_RX,
			-G_MAX, G_MAX, 0, 0);
	input_set_abs_params(client_data->accbuf_dev, ABS_RY,
			-G_MAX, G_MAX, 0, 0);
	err = input_register_device(client_data->accbuf_dev);
	if (err) {
		PERR("unable to register input device %s\n",
				client_data->accbuf_dev->name);
		goto clean_exit2;
	}

	client_data->acc_buffer_smi230_samples = true;
	client_data->acc_enable = false;

	mutex_init(&client_data->acc_sensor_buff);

	p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_100_HZ;
	p_smi230_dev->accel_cfg.bw = SMI230_ACCEL_BW_NORMAL;
	p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_4G;

	err |= smi230_acc_set_meas_conf(p_smi230_dev);
	smi230_delay(100);

	err |= smi230_acc_fifo_reset(p_smi230_dev);

	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_ACTIVE;
	smi230_acc_set_power_mode(p_smi230_dev);
	client_data->timestamp_old = ktime_get_boottime_ns();

	return 1;

clean_exit2:
	input_free_device(client_data->accbuf_dev);
clean_exit1:
	for (i = 0; i < SMI_ACC_MAXSAMPLE; i++)
		kmem_cache_free(client_data->smi_acc_cachepool,
				client_data->smi230_acc_samplist[i]);
	kmem_cache_destroy(client_data->smi_acc_cachepool);
	return err;
}
static void smi230_acc_input_cleanup(struct smi230_client_data *client_data)
{
	int i = 0;

	input_unregister_device(client_data->accbuf_dev);
	input_free_device(client_data->accbuf_dev);
	for (i = 0; i < SMI_ACC_MAXSAMPLE; i++)
		kmem_cache_free(client_data->smi_acc_cachepool,
				client_data->smi230_acc_samplist[i]);
	kmem_cache_destroy(client_data->smi_acc_cachepool);
}
#else
static int smi230_acc_early_buff_init(struct smi230_client_data *client_data)
{
	return 1;
}
static void smi230_acc_input_cleanup(struct smi230_client_data *client_data)
{
}
#endif

static void
smi230_data_sync_ready_handle(struct smi230_client_data *client_data)
{
	struct smi230_sensor_data accel_data;
	struct smi230_sensor_data gyro_data;
	struct smi230_sensor_data accel_sync;
	struct timespec64 ts;
	int err = 0;

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;
	err = smi230_get_synchronized_data(&accel_sync, &gyro_data,
					   p_smi230_dev);
	if (err != SMI230_OK)
		return;

	ts = ns_to_timespec64(client_data->timestamp);

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_sync.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_sync.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_sync.z);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)gyro_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)gyro_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)gyro_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);

	input_sync(client_data->input);
}

static void smi230_orientation_handle(struct smi230_client_data *client_data)
{
	struct smi230_orient_out orient_out;
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;

	err = smi230_get_orient_output(&orient_out, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("get orient output error!");
		return;
	}

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW,
		    orient_out.portrait_landscape + 1);

	input_sync(client_data->input);

	PINFO("orientation detected portrait %u, faceup %u.",
	      orient_out.portrait_landscape, orient_out.faceup_down);
}

static void smi230_no_motion_handle(struct smi230_client_data *client_data)
{
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW,
		    (int)no_motion_cfg.threshold);

	input_sync(client_data->input);

	PINFO("no motion detected");
}

static void smi230_anymotion_handle(struct smi230_client_data *client_data)
{
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW,
		    (int)anymotion_cfg.threshold);

	input_sync(client_data->input);

	PINFO("anymotion int detected");
}

static void smi230_high_g_handle(struct smi230_client_data *client_data)
{
	struct smi230_high_g_out high_g_out;
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;

	err = smi230_get_high_g_output(&high_g_out, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("get high-g output error!");
		return;
	}

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW,
		    (int)(high_g_out.x | high_g_out.y | high_g_out.z));

	input_sync(client_data->input);

	PINFO("high-g detected x %u, y %u, z %u.", high_g_out.x, high_g_out.y,
	      high_g_out.z);
}

static void smi230_low_g_handle(struct smi230_client_data *client_data)
{
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);
	input_event(client_data->input, EV_MSC, MSC_RAW,
		    (int)low_g_cfg.threshold);

	input_sync(client_data->input);

	PINFO("low-g detected.");
}

static void smi230_acc_fifo_full_handle(struct smi230_client_data *client_data)
{
	struct smi230_fifo_frame fifo;
	int err = 0, i;
	uint16_t fifo_length;
	uint32_t tsamp;
	uint64_t timestamp_ns;
	struct timespec64 ts;

	err = smi230_acc_get_fifo_length(&fifo_length, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("FIFO read fifo_length error!");
		return;
	}

	fifo.length = fifo_length;
	fifo.data = fifo_buf;
	err = smi230_acc_read_fifo_data(&fifo, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("FIFO read data error!");
		return;
	}

	/* make sure all frames are read out,
	 * the actual frame numbers will be returned
	 * through fifo_length itself
	 */
	fifo_length = SMI230_MAX_ACC_FIFO_FRAME;
	err = smi230_acc_extract_accel(fifo_accel_data, &fifo_length, &fifo,
				       p_smi230_dev);

	/* No accel frames were extracted although the FIFO signalled full.
	 * This happens on a partial/empty or stuck FIFO read (most likely at
	 * low ODR or right after a suspend/re-activate cycle). Reset the FIFO
	 * to clear the stuck state and re-arm the FIFO-full interrupt, and
	 * guard the div_u64() below against a zero divisor, which would be a
	 * divide-by-zero in the IRQ thread and would halt the event stream.
	 */
	if (fifo_length == 0) {
		PINFO("ACC FIFO full yielded no frames, resetting FIFO");
		smi230_acc_fifo_reset(p_smi230_dev);
		return;
	}

	tsamp = div_u64(client_data->timestamp - client_data->timestamp_old,
			fifo_length);
	timestamp_ns = client_data->timestamp_old;
	client_data->timestamp_old = client_data->timestamp;

	for (i = 0; i < fifo_length; i++) {
		timestamp_ns += tsamp;
		ts = ns_to_timespec64(timestamp_ns);

		input_event(client_data->input, EV_MSC, MSC_TIMESTAMP,
			    ts.tv_sec);
		input_event(client_data->input, EV_MSC, MSC_TIMESTAMP,
			    ts.tv_nsec);
		input_event(client_data->input, EV_MSC, MSC_RAW,
			    (int)fifo_accel_data[i].x);
		input_event(client_data->input, EV_MSC, MSC_RAW,
			    (int)fifo_accel_data[i].y);
		input_event(client_data->input, EV_MSC, MSC_RAW,
			    (int)fifo_accel_data[i].z);
		input_sync(client_data->input);
		store_acc_boot_sample(client_data, fifo_accel_data[i].x,
				fifo_accel_data[i].y, fifo_accel_data[i].z, ts);
	}
}

static void smi230_acc_fifo_wm_handle(struct smi230_client_data *client_data)
{
	struct smi230_fifo_frame fifo;
	int err = 0, i;
	uint16_t fifo_length, mod;
	uint32_t tsamp;
	uint64_t timestamp_ns;
	uint64_t now;
	bool first_pass = true;
	struct timespec64 ts;

	err = smi230_acc_get_fifo_length(&fifo_length, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("FIFO read fifo_length error!");
		return;
	}
	mod = p_smi230_dev->accel_cfg.fifo_wm % 7;

	while (fifo_length * 2 >= p_smi230_dev->accel_cfg.fifo_wm) {
		if (mod == 0)
			fifo.length = p_smi230_dev->accel_cfg.fifo_wm;
		else
			fifo.length = p_smi230_dev->accel_cfg.fifo_wm - mod + 7;

		fifo.data = fifo_buf;
		err = smi230_acc_read_fifo_data(&fifo, p_smi230_dev);
		if (err != SMI230_OK) {
			PERR("FIFO read data error!");
			return;
		}

		/* make sure all frames are read out,
		 * the actual frame numbers will be returned
		 * through fifo_length itself
		 */
		fifo_length = SMI230_MAX_ACC_FIFO_FRAME;
		err = smi230_acc_extract_accel(fifo_accel_data, &fifo_length,
					       &fifo, p_smi230_dev);

		/* Overflow recovery. The accel FIFO runs in stop-at-full mode,
		 * so once it overflows the buffer freezes: no new samples are
		 * stored, the fill level stays at/above the watermark and no
		 * further watermark edge is generated, which permanently stops
		 * the accel interrupt. The overflow surfaces here either as a
		 * Skip Frame (skipped_frame_count > 0) or as a read that yields
		 * no accel frames (fifo_length == 0) while the FIFO still
		 * reported data. Reset the FIFO (0xB0 -> ACC_SOFTRESET) to
		 * clear the overrun and re-arm the watermark interrupt. The
		 * early break also guards the div_u64() below against a
		 * fifo_length of 0.
		 */
		if (fifo.skipped_frame_count > 0 || fifo_length == 0) {
			PINFO("ACC FIFO overflow detected (skipped %u), resetting FIFO",
			      fifo.skipped_frame_count);
			smi230_acc_fifo_reset(p_smi230_dev);
			break;
		}

		/* First pass uses the timestamp captured in the top-half at
		 * IRQ time. Subsequent passes drain FIFO data that arrived
		 * after that instant, so capture a fresh timestamp for each
		 * of them to keep the per-sample spacing meaningful.
		 */
		if (first_pass) {
			now = client_data->timestamp;
			first_pass = false;
		} else {
			now = ktime_get_boottime_ns();
		}

		/* Guard against a non-monotonic timestamp: a watermark IRQ
		 * can latch an edge time while a previous multi-pass drain is
		 * still advancing timestamp_old with fresh ktime values. In
		 * that case the staged edge time may predate timestamp_old,
		 * which would underflow the unsigned subtraction below and
		 * produce a bogus sample period. Fall back to the current
		 * time, which is always >= timestamp_old.
		 */
		if (now <= client_data->timestamp_old)
			now = ktime_get_boottime_ns();

		tsamp = div_u64(now - client_data->timestamp_old, fifo_length);
		timestamp_ns = client_data->timestamp_old;
		client_data->timestamp_old = now;

		for (i = 0; i < fifo_length; i++) {
			timestamp_ns += tsamp;
			ts = ns_to_timespec64(timestamp_ns);

			input_event(client_data->input, EV_MSC,
				    MSC_TIMESTAMP, ts.tv_sec);
			input_event(client_data->input, EV_MSC,
				    MSC_TIMESTAMP, ts.tv_nsec);
			input_event(client_data->input, EV_MSC, MSC_RAW,
				    (int)fifo_accel_data[i].x);
			input_event(client_data->input, EV_MSC, MSC_RAW,
				    (int)fifo_accel_data[i].y);
			input_event(client_data->input, EV_MSC, MSC_RAW,
				    (int)fifo_accel_data[i].z);
			input_sync(client_data->input);
			store_acc_boot_sample(client_data, fifo_accel_data[i].x,
					fifo_accel_data[i].y,
					fifo_accel_data[i].z, ts);
		}
		err = smi230_acc_get_fifo_length(&fifo_length, p_smi230_dev);
		if (err != SMI230_OK) {
			PERR("FIFO read fifo_length error!");
			return;
		}
		if (p_smi230_dev->accel_cfg.power == SMI230_ACCEL_PM_SUSPEND)
			break;
	}
}

static void smi230_new_data_ready_handle(struct smi230_client_data *client_data)
{
	struct smi230_sensor_data accel_data;
	int err = 0;
	struct timespec64 ts;
	ts = ns_to_timespec64(client_data->timestamp);

	err = smi230_acc_get_data(&accel_data, p_smi230_dev);
	if (err != SMI230_OK)
		return;

	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_sec);
	input_event(client_data->input, EV_MSC, MSC_TIMESTAMP, ts.tv_nsec);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.x);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.y);
	input_event(client_data->input, EV_MSC, MSC_RAW, (int)accel_data.z);

	input_sync(client_data->input);
}

static int smi230_acc_toggle_int_pin(uint8_t enable)
{
	int err;
	uint8_t reg_addr = 0;
	uint8_t data = 0;

	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1))
		reg_addr = SMI230_ACCEL_INT1_IO_CONF_REG;
	else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2))
		reg_addr = SMI230_ACCEL_INT2_IO_CONF_REG;
	else {
		PERR("Invalid Kconfig for interrupt pin.");
		return SMI230_E_INVALID_CONFIG;
	}

	err = smi230_acc_get_regs(reg_addr, &data, 1, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("Error reading INT_IO_CONF_REG");
		return err;
	}

	data = SMI230_SET_BITS(data, SMI230_ACCEL_INT_IO, enable);

	err = smi230_acc_set_regs(reg_addr, &data, 1, p_smi230_dev);
	if (err != SMI230_OK)
		PERR("Error writing INT_IO_CONF_REG");

	return err;
}

static irqreturn_t smi230_irq_work_func(int irq, void *handle)
{
	struct smi230_client_data *client_data = handle;
	int err = 0;
	uint8_t int_stat[2];

	mutex_lock(&interrupt_handling_lock);
	if (IS_ENABLED(CONFIG_SMI230_ACC_FIFO)) {
		err = smi230_acc_toggle_int_pin(0);
		if (err != SMI230_OK)
			PERR("deactivate int pin error");
	}

	err = smi230_acc_get_regs(SMI230_ACCEL_INT_STAT_0_REG, int_stat, 2,
				  p_smi230_dev);
	if (err) {
		PERR("read int status error");
		/* Re-arm the interrupt pin before bailing out. In FIFO mode the
		 * pin was masked at the top of this handler; returning without
		 * re-enabling it would leave the accel interrupt permanently
		 * masked after a single transient bus error, halting the event
		 * stream until the next power cycle.
		 */
		goto reenable_int;
	}

	if (IS_ENABLED(CONFIG_SMI230_ACC_FIFO)) {
		if (int_stat[1] & SMI230_ACCEL_FIFO_WM)
			smi230_acc_fifo_wm_handle(client_data);
		if (int_stat[1] & SMI230_ACCEL_FIFO_FULL)
			smi230_acc_fifo_full_handle(client_data);
	} else if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
		if (int_stat[0] & SMI230_ACCEL_DATA_SYNC_INT_ENABLE)
			smi230_data_sync_ready_handle(client_data);
	} else {
		if (int_stat[1] & SMI230_ACCEL_DATA_READY_INT)
			smi230_new_data_ready_handle(client_data);
	}

	if (int_stat[0] & SMI230_ACCEL_ANY_MOT_INT_ENABLE)
		smi230_anymotion_handle(client_data);

	if (int_stat[0] & SMI230_ACCEL_ORIENT_INT_ENABLE)
		smi230_orientation_handle(client_data);

	if (int_stat[0] & SMI230_ACCEL_NO_MOT_INT_ENABLE)
		smi230_no_motion_handle(client_data);

	if (int_stat[0] & SMI230_ACCEL_HIGH_G_INT_ENABLE)
		smi230_high_g_handle(client_data);

	if (int_stat[0] & SMI230_ACCEL_LOW_G_INT_ENABLE)
		smi230_low_g_handle(client_data);

reenable_int:

	if (IS_ENABLED(CONFIG_SMI230_ACC_FIFO)) {
		err = smi230_acc_toggle_int_pin(1);
		if (err != SMI230_OK)
			PERR("activate int pin error");
	}
	mutex_unlock(&interrupt_handling_lock);
	return IRQ_HANDLED;
}

static irqreturn_t smi230_irq_handle(int irq, void *handle)
{
	struct smi230_client_data *client_data = handle;

	client_data->timestamp = ktime_get_boottime_ns();
	return IRQ_WAKE_THREAD;
}

static void smi230_free_irq(struct smi230_client_data *client_data)
{
	free_irq(client_data->IRQ, client_data);
	gpio_free(client_data->gpio_pin);
}

static int smi230_request_irq(struct smi230_client_data *client_data)
{
	int err = 0;
	client_data->IRQ = p_smi230_dev->irq;

	client_data->gpio_pin =
		of_get_named_gpio(client_data->dev->of_node, "gpio_irq", 0);
	PINFO("SMI230_ACC gpio number:%d\n", client_data->gpio_pin);
	err = gpio_request_one(client_data->gpio_pin, GPIOF_IN,
			       "smi230_acc_interrupt");
	if (err < 0) {
		PDEBUG("gpio_request_one\n");
		return err;
	}
	err = gpio_direction_input(client_data->gpio_pin);
	if (err < 0) {
		PDEBUG("gpio_direction_input\n");
		return err;
	}
	client_data->IRQ = gpio_to_irq(client_data->gpio_pin);

	err = request_threaded_irq(client_data->IRQ, smi230_irq_handle,
				   smi230_irq_work_func, IRQF_TRIGGER_RISING,
				   SENSOR_ACC_NAME, client_data);
	if (err < 0) {
		PDEBUG("request_irq\n");
		return err;
	}
	return err;
}

static void smi230_input_destroy(struct smi230_client_data *client_data)
{
	struct input_dev *dev = client_data->input;
	input_unregister_device(dev);
	/* to avoid underflow of refcount, do a checck before call free device*/
	if (dev->devres_managed)
		input_free_device(dev);
}

int smi230_acc_remove(struct device *dev)
{
	int err = 0;
	struct smi230_client_data *client_data = dev_get_drvdata(dev);

	if (NULL != client_data) {
		smi230_acc_input_cleanup(client_data);
		smi230_free_irq(client_data);
		sysfs_remove_group(&client_data->input->dev.kobj,
				   &smi230_attribute_group);
		smi230_input_destroy(client_data);
		kfree(client_data);
	}
	return err;
}

int smi230_acc_shutdown(struct device *dev)
{
	struct smi230_client_data *client_data = dev_get_drvdata(dev);
	int ret = 0;

	/* Disable IRQ to prevent new threaded handlers */
	disable_irq(client_data->IRQ);

	mutex_lock(&interrupt_handling_lock);
	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
	PINFO("Sensor %s Shutdown: suspended", SENSOR_ACC_NAME);
	ret = smi230_acc_set_power_mode(p_smi230_dev);
	mutex_unlock(&interrupt_handling_lock);

	/* Free IRQ to ensure no handler runs after shutdown */
	free_irq(client_data->IRQ, client_data);

	return ret;
}

static int smi230_acc_configuration(struct smi230_dev *p_smi230_dev)
{
	int err;
#ifdef CONFIG_SMI230_ACC_FIFO
	struct accel_fifo_config fifo_config;
#endif

#ifdef CONFIG_SMI230_DATA_SYNC
	struct smi230_data_sync_cfg sync_cfg;
#endif

	/* Reset the accelerometer and wait for 1 ms - delay taken care inside the function */
	err = smi230_acc_soft_reset(p_smi230_dev);

	/*! Max read/write length (maximum supported length is 32).
	 To be set by the user */
	/*set accel power mode */
	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_ACTIVE;
	err |= smi230_acc_set_power_mode(p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	PINFO("ACC FIFO set int1 config");
	/*configure int1 as accel FIFO interrupt pin */
	int_config.accel_int_config_1.int_pin_cfg.enable_int_pin =
		SMI230_ENABLE;

	/*disable acc int2*/
	int_config.accel_int_config_2.int_pin_cfg.enable_int_pin =
		SMI230_DISABLE;
#endif

#ifdef CONFIG_SMI230_ACC_INT2
	PINFO("ACC FIFO set int2 config");
	/*disable acc int1*/
	int_config.accel_int_config_1.int_pin_cfg.enable_int_pin =
		SMI230_DISABLE;

	/*configure int2 as accel FIFO interrupt pin */
	int_config.accel_int_config_2.int_pin_cfg.enable_int_pin =
		SMI230_ENABLE;
#endif

	p_smi230_dev->accel_cfg.odr = SMI230_ACCEL_ODR_100_HZ;
	p_smi230_dev->accel_cfg.bw = SMI230_ACCEL_BW_NORMAL;
	p_smi230_dev->accel_cfg.range = SMI230_ACCEL_RANGE_4G;

	err |= smi230_acc_set_meas_conf(p_smi230_dev);
	smi230_delay(100);

#ifdef CONFIG_SMI230_ACC_FIFO
	PINFO("ACC FIFO is enabled");

	int_config.accel_int_config_1.int_channel = SMI230_INT_CHANNEL_1;
	int_config.accel_int_config_1.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_1.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;

	int_config.accel_int_config_2.int_channel = SMI230_INT_CHANNEL_2;
	int_config.accel_int_config_2.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_2.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;
#ifdef CONFIG_SMI230_ACC_FIFO_WM
	PINFO("ACC FIFO watermark is enabled");
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_FIFO_WM_INT;
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_FIFO_WM_INT;
	err |= smi230_acc_set_fifo_wm(70, p_smi230_dev);
	p_smi230_dev->accel_cfg.fifo_wm = 70;
#endif
#ifdef CONFIG_SMI230_ACC_FIFO_FULL
	PINFO("ACC FIFO full is enabled");
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_FIFO_FULL_INT;
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_FIFO_FULL_INT;
#endif

#ifdef CONFIG_SMI230_ACC_INT1
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif
	if (err != SMI230_OK) {
		PERR("Set int config failed");
		return err;
	}

	fifo_config.mode = SMI230_ACC_FIFO_MODE;
	fifo_config.accel_en = 1;
	err |= smi230_acc_set_fifo_config(&fifo_config, p_smi230_dev);

	if (err != SMI230_OK) {
		PERR("FIFO HW init failed");
		return err;
	}

	smi230_delay(100);

#else /* new data */

	PINFO("ACC new data is enabled");

#ifdef CONFIG_SMI230_ACC_INT1
	PINFO("ACC new data set int1 config");
	int_config.accel_int_config_1.int_channel = SMI230_INT_CHANNEL_1;
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_DATA_RDY_INT;
	int_config.accel_int_config_1.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_1.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;

	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	PINFO("ACC new data set int2 config");
	int_config.accel_int_config_2.int_channel = SMI230_INT_CHANNEL_2;
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_DATA_RDY_INT;
	int_config.accel_int_config_2.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_2.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;

	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("ACC new data init failed");
		return err;
	}

	smi230_delay(100);

#endif

	PINFO("sensor features enabled");
	/* API uploads the smi230 config file onto the device and wait for 150ms
	   to enable the data synchronization - delay taken care inside the function */
	err |= smi230_apply_config_file(p_smi230_dev);
	if (err == SMI230_OK)
		PINFO("Configuration file transfer succeed!");

	else {
		PERR("Configuration file transfer error!");
		return err;
	}

#ifdef CONFIG_SMI230_DATA_SYNC
	/*! Mode (0 = off, 1 = 400Hz, 2 = 1kHz, 3 = 2kHz) */
	sync_cfg.mode = SMI230_ACCEL_DATA_SYNC_MODE_2000HZ;
	err |= smi230_configure_data_synchronization(sync_cfg, p_smi230_dev);

	/*set accel interrupt pin configuration*/
	/*configure host data ready interrupt */
	int_config.accel_int_config_1.int_channel = SMI230_INT_CHANNEL_1;
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_SYNC_INPUT;
	int_config.accel_int_config_1.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_1.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;
	int_config.accel_int_config_1.int_pin_cfg.enable_int_pin =
		SMI230_ENABLE;

	/*configure Accel syncronization input interrupt pin */
	int_config.accel_int_config_2.int_channel = SMI230_INT_CHANNEL_2;
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_SYNC_DATA_RDY_INT;
	int_config.accel_int_config_2.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;
	int_config.accel_int_config_2.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;
	int_config.accel_int_config_2.int_pin_cfg.enable_int_pin =
		SMI230_ENABLE;

	/*set gyro interrupt pin configuration*/
	int_config.gyro_int_config_1.int_channel = SMI230_INT_CHANNEL_3;
	int_config.gyro_int_config_1.int_type = SMI230_GYRO_DATA_RDY_INT;
	int_config.gyro_int_config_1.int_pin_cfg.enable_int_pin = SMI230_ENABLE;
	int_config.gyro_int_config_1.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;
	int_config.gyro_int_config_1.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;

	int_config.gyro_int_config_2.int_channel = SMI230_INT_CHANNEL_4;
	int_config.gyro_int_config_2.int_type = SMI230_GYRO_DATA_RDY_INT;
	int_config.gyro_int_config_2.int_pin_cfg.enable_int_pin =
		SMI230_DISABLE;
	int_config.gyro_int_config_2.int_pin_cfg.lvl = SMI230_INT_ACTIVE_HIGH;
	int_config.gyro_int_config_2.int_pin_cfg.output_mode =
		SMI230_INT_MODE_PUSH_PULL;

	/* Enable synchronization interrupt pin */
	err |= smi230_set_data_sync_int_config(&int_config, p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("Data sync HW init failed");
		return err;
	}
#endif

	orientation_cfg.ud_en = 1;
	orientation_cfg.mode = 0;
	orientation_cfg.blocking = 0x3;
	orientation_cfg.theta = 0x28;
	orientation_cfg.hysteresis = 0x80;
	orientation_cfg.enable = 0;

#ifdef CONFIG_SMI230_ACC_ORIENTATION
	orientation_cfg.enable = 1;
	smi230_set_orient_config(&orientation_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_ORIENT_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_ORIENT_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set orientation interrupt failed");
		return err;
	}
#endif

	no_motion_cfg.threshold = 0xAA;
	no_motion_cfg.enable = 0x0;
	no_motion_cfg.duration = 0x5;
	no_motion_cfg.select_x = 0x1;
	no_motion_cfg.select_y = 0x1;
	no_motion_cfg.select_z = 0x1;

#ifdef CONFIG_SMI230_ACC_NO_MOTION
	no_motion_cfg.enable = 0x1;
	smi230_set_no_motion_config(&no_motion_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_NO_MOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_NO_MOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set orientation interrupt failed");
		return err;
	}
#endif

	anymotion_cfg.threshold = 0xAA;
	anymotion_cfg.enable = 0x0;
	anymotion_cfg.duration = 0x5;
	anymotion_cfg.x_en = 0x1;
	anymotion_cfg.y_en = 0x0;
	anymotion_cfg.z_en = 0x0;

#ifdef CONFIG_SMI230_ACC_ANYMOTION
	anymotion_cfg.enable = 0x1;
	smi230_configure_anymotion(&anymotion_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_ANYMOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_ANYMOTION_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set anymotion interrupt failed");
		return err;
	}
#endif

	high_g_cfg.threshold = 0xC00;
	high_g_cfg.hysteresis = 0x3E8;
	high_g_cfg.select_x = 0x1;
	high_g_cfg.select_y = 0x1;
	high_g_cfg.select_z = 0x1;
	high_g_cfg.enable = 0x0;
	high_g_cfg.duration = 0x4;

#ifdef CONFIG_SMI230_ACC_HIGH_G
	high_g_cfg.enable = 0x1;
	smi230_set_high_g_config(&high_g_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_HIGH_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_HIGH_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set high-g interrupt failed");
		return err;
	}
#endif

	low_g_cfg.threshold = 0x200;
	low_g_cfg.hysteresis = 0x100;
	low_g_cfg.enable = 0x0;
	low_g_cfg.duration = 0x0;

#ifdef CONFIG_SMI230_ACC_LOW_G
	low_g_cfg.enable = 0x1;
	smi230_set_low_g_config(&low_g_cfg, p_smi230_dev);

#ifdef CONFIG_SMI230_ACC_INT1
	int_config.accel_int_config_1.int_type = SMI230_ACCEL_LOW_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_1,
					 p_smi230_dev);
#endif
#ifdef CONFIG_SMI230_ACC_INT2
	int_config.accel_int_config_2.int_type = SMI230_ACCEL_LOW_G_INT;
	err |= smi230_acc_set_int_config(&int_config.accel_int_config_2,
					 p_smi230_dev);
#endif

	if (err != SMI230_OK) {
		PERR("set high-g interrupt failed");
		return err;
	}
#endif

#ifndef CONFIG_SMI230_DATA_SYNC
#ifndef CONFIG_SMI230_DEBUG
	/*if not for the convenience of debugging, sensors should be disabled at startup*/
	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
	err |= smi230_acc_set_power_mode(p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("set power mode failed");
		return err;
	}
#endif
#endif
	return err;
}

int smi230_acc_probe(struct device *dev, struct smi230_dev *smi230_dev)
{
	int err = 0;
	struct smi230_client_data *client_data = NULL;

	if (dev == NULL || smi230_dev == NULL)
		return -EINVAL;

	p_smi230_dev = smi230_dev;

	client_data = kzalloc(sizeof(struct smi230_client_data), GFP_KERNEL);
	if (NULL == client_data) {
		PERR("no memory available");
		err = -ENOMEM;
		goto exit_directly;
	}

	client_data->dev = dev;
	dev_set_drvdata(dev, client_data);

	err = smi230_acc_configuration(p_smi230_dev);
	if (err != SMI230_OK) {
		PERR("sensor configuration failed.");
		goto exit_free_client_data;
	}

	/*acc input device init */
	err = smi230_input_init(client_data);
	if (err < 0) {
		PERR("input init failed");
		goto exit_free_client_data;
	}

	/* sysfs node creation */
	err = sysfs_create_group(&client_data->input->dev.kobj,
				 &smi230_attribute_group);
	if (err < 0) {
		PERR("sysfs create failed");
		goto exit_cleanup_input;
	}

	/*request irq and config*/
	err = smi230_request_irq(client_data);
	if (err < 0) {
		PERR("Request irq failed");
		goto exit_cleanup_sysfs;
	}

	err = smi230_acc_early_buff_init(client_data);
	if (err != 1)
		return err;

	PINFO("Sensor %s was probed successfully", SENSOR_ACC_NAME);

	return 0;
exit_cleanup_sysfs:
	sysfs_remove_group(&client_data->input->dev.kobj,
			   &smi230_attribute_group);
exit_cleanup_input:
	smi230_input_destroy(client_data);
exit_free_client_data:
	if (client_data != NULL)
		kfree(client_data);
exit_directly:
	return err;
}

int smi230_acc_suspend(struct device *dev)
{
	int ret = 0;

	//backup the power mode before sleeping
	p_smi230_dev->accel_cfg.power_bak = p_smi230_dev->accel_cfg.power;
	mutex_lock(&interrupt_handling_lock);
	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
	ret = smi230_acc_set_power_mode(p_smi230_dev);
	PINFO("Sensor %s Suspended", SENSOR_ACC_NAME);
	mutex_unlock(&interrupt_handling_lock);
	return ret;
}

int smi230_acc_resume(struct device *dev)
{
	int ret = 0;

	mutex_lock(&interrupt_handling_lock);
	p_smi230_dev->accel_cfg.power = p_smi230_dev->accel_cfg.power_bak;
	ret = smi230_acc_set_power_mode(p_smi230_dev);
	PINFO("Sensor %s Resumed", SENSOR_ACC_NAME);
	mutex_unlock(&interrupt_handling_lock);
	return ret;
}

int smi230_acc_freeze(struct device *dev)
{
	int ret = 0;

	//backup the power mode before freezing
	p_smi230_dev->accel_cfg.power_bak = p_smi230_dev->accel_cfg.power;

	mutex_lock(&interrupt_handling_lock);
	p_smi230_dev->accel_cfg.power = SMI230_ACCEL_PM_SUSPEND;
	PINFO("Sensor %s Freezed", SENSOR_ACC_NAME);
	ret = smi230_acc_set_power_mode(p_smi230_dev);
	mutex_unlock(&interrupt_handling_lock);
	return ret;
}

int smi230_acc_restore(struct device *dev)
{
	int ret = 0;

	mutex_lock(&interrupt_handling_lock);
	p_smi230_dev->accel_cfg.power = p_smi230_dev->accel_cfg.power_bak;
	PINFO("Sensor %s Restored", SENSOR_ACC_NAME);
	ret = smi230_acc_set_power_mode(p_smi230_dev);
	mutex_unlock(&interrupt_handling_lock);
	return ret;
}
