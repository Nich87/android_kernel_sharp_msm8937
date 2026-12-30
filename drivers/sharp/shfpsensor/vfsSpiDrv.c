/*! @file vfsSpiDrv.c
*******************************************************************************
**  SPI Driver Interface Functions
**
**  This file contains the SPI driver interface functions.
**
**  Copyright (C) 2011-2013 Validity Sensors, Inc.
**  This program is free software; you can redistribute it and/or
**  modify it under the terms of the GNU General Public License
**  as published by the Free Software Foundation; either version 2
**  of the License, or (at your option) any later version.
**  
**  This program is distributed in the hope that it will be useful,
**  but WITHOUT ANY WARRANTY; without even the implied warranty of
**  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
**  GNU General Public License for more details.
**  
**  You should have received a copy of the GNU General Public License
**  along with this program; if not, write to the Free Software
**  Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
**  
*/

#include <linux/kernel.h>
#include <linux/cdev.h>
#include <linux/list.h>
#include <linux/mutex.h>
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/wakelock.h>
#ifdef CONFIG_SHTERM
#include "sharp/shterm_k.h"
#endif
#else
#include <linux/spi/spi.h>
#endif

#include <linux/init.h>
#include <linux/module.h>
#include <linux/ioctl.h>
#include <linux/fs.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/slab.h>

#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/gpio.h>
#include <linux/i2c/twl.h>
#include <linux/wait.h>
#include <linux/uaccess.h>
#include <linux/irq.h>
#include <linux/compat.h>

#include <asm-generic/siginfo.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/jiffies.h>

#include <vfsSpiDrv.h>

#define VALIDITY_PART_NAME "validity_fingerprint"
static LIST_HEAD(device_list);
static DEFINE_MUTEX(device_list_mutex);
static struct class *vfsspi_device_class;
static int gpio_irq;

#ifdef CONFIG_OF
static struct of_device_id validity_metallica_table[] = {
	{ .compatible = "validity,metallica",},
	{ },
};
#else
#define validity_metallica_table NULL
#endif

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
static unsigned int sh_irq_cnt = 0;
static int sh_force_poweroff = 0;

static int sh_debug_shfpsensor = 0;
module_param(sh_debug_shfpsensor, int, 0664);

#undef pr_debug
#define pr_debug(fmt, ...) \
	if (sh_debug_shfpsensor & 1) {\
		printk(KERN_DEBUG pr_fmt(fmt), ##__VA_ARGS__);\
	}
#undef pr_info
#define pr_info(fmt, ...) \
	if (sh_debug_shfpsensor & 1) {\
		printk(KERN_INFO pr_fmt(fmt), ##__VA_ARGS__);\
	}
#endif /*CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE*/


/*
 * vfsspi_devData - The spi driver private structure
 * @devt:Device ID
 * @vfs_spi_lock:The lock for the spi device
 * @spi:The spi device
 * @device_entry:Device entry list
 * @buffer_mutex:The lock for the transfer buffer
 * @is_opened:Indicates that driver is opened
 * @buffer:buffer for transmitting data
 * @null_buffer:buffer for transmitting zeros
 * @stream_buffer:buffer for transmitting data stream
 * @stream_buffer_size:streaming buffer size
 * @drdy_pin:DRDY GPIO pin number
 * @sleep_pin:Sleep GPIO pin number
 * @user_pid:User process ID, to which the kernel signal
 *	indicating DRDY event is to be sent
 * @signal_id:Signal ID which kernel uses to indicating
 *	user mode driver that DRDY is asserted
 * @current_spi_speed:Current baud rate of SPI master clock
 */
struct vfsspi_device_data {
	dev_t devt;
	struct cdev cdev;
	spinlock_t vfs_spi_lock;
#if CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	struct spi_device *spi;
	struct wake_lock ttw_wl;
#endif
	struct list_head device_entry;
	struct mutex buffer_mutex;
	unsigned int is_opened;
	unsigned char *buffer;
	unsigned char *null_buffer;
	unsigned char *stream_buffer;
	size_t stream_buffer_size;
	unsigned int drdy_pin;
	unsigned int sleep_pin;
#if DO_CHIP_SELECT
	unsigned int cs_pin;
#endif
	int user_pid;
	int signal_id;
	unsigned int current_spi_speed;
	unsigned int is_drdy_irq_enabled;
	unsigned int drdy_ntf_type;
	struct mutex kernel_lock;
	struct regulator *shfp_vcc_supply; /* SOVCC(1.8V) regulator */
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS
	struct device *fp_device;
	unsigned int reguletor_on;
	unsigned int sh_check_poweron_result;
	unsigned int sh_check_poweroff_result;
	unsigned int sh_check_reset_result;
#endif	/* CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS */
};

#ifdef VFSSPI_32BIT
/*
 * Used by IOCTL compat command:
 *         VFSSPI_IOCTL_RW_SPI_MESSAGE
 *
 * @rx_buffer:pointer to retrieved data
 * @tx_buffer:pointer to transmitted data
 * @len:transmitted/retrieved data size
 */
struct vfsspi_compat_ioctl_transfer {
	compat_uptr_t rx_buffer;
	compat_uptr_t tx_buffer;
	unsigned int len;
};
#endif

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
static int vfsspi_power_ctrl(struct vfsspi_device_data *vfsspi_device, unsigned long arg)
{
	int ret = 0;

	pr_debug("vfsspi_power_ctrl\n");

	if (arg) {
		if (vfsspi_device->reguletor_on == 0) {
			if(sh_force_poweroff) {
				pr_debug("sh_force_poweroff enabled\n");
				return -1;
			}

			ret = regulator_enable(vfsspi_device->shfp_vcc_supply);
			if (ret < 0) {
				pr_err("%s Vcc fail to ON.  rc[%d]\n", __func__, ret);
				regulator_disable(vfsspi_device->shfp_vcc_supply);
			} else {
				mdelay(5);
				sh_irq_cnt = 0;
				vfsspi_device->reguletor_on = 1;
				pr_debug("%s: fpsensor on\n", __func__);
				ret = gpio_direction_output(vfsspi_device->sleep_pin, 1);
				if (ret < 0) {
					pr_err("gpio_direction_output SLEEP failed\n");
				}
			}
		}
	} else {
		if (vfsspi_device->reguletor_on != 0) {
			pr_debug("%s: fpsensor off\n", __func__);
			ret = gpio_direction_output(vfsspi_device->sleep_pin, 0);
			if (ret < 0) {
				pr_err("gpio_direction_output SLEEP failed\n");
			}
			regulator_disable(vfsspi_device->shfp_vcc_supply);
			vfsspi_device->reguletor_on = 0;
			sh_irq_cnt = 0;
		}
	}

#ifdef CONFIG_SHTERM
	if (vfsspi_device->reguletor_on) {
		shterm_k_set_info( SHTERM_INFO_FINGER_AUTH, 1);
	} else {
		shterm_k_set_info( SHTERM_INFO_FINGER_AUTH, 0);
	}
#endif

	return ret;
}
#endif /*CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE*/

static int vfsspi_sendDrdyEventFd(struct vfsspi_device_data *vfsSpiDev);
static int vfsspi_sendDrdyNotify(struct vfsspi_device_data *vfsSpiDev);

static int vfsspi_send_drdy_signal(struct vfsspi_device_data *vfsspi_device)
{
	struct task_struct *t;
	int ret = 0;

	pr_debug("vfsspi_send_drdy_signal\n");

	if (vfsspi_device->user_pid != 0) {
		rcu_read_lock();
		/* find the task_struct associated with userpid */
		pr_debug("Searching task with PID=%08x\n",
			vfsspi_device->user_pid);
		t = pid_task(find_pid_ns(vfsspi_device->user_pid, &init_pid_ns),
			     PIDTYPE_PID);
		if (t == NULL) {
			pr_debug("No such pid\n");
			rcu_read_unlock();
			return -ENODEV;
		}
		rcu_read_unlock();
		/* notify DRDY signal to user process */
		ret = send_sig_info(vfsspi_device->signal_id,
				    (struct siginfo *)1, t);
		if (ret < 0)
			pr_err("Error sending signal\n");

	} else {
		pr_err("pid not received yet\n");
	}

	return ret;
}

/* Return no. of bytes written to device. Negative number for errors */
static inline ssize_t vfsspi_writeSync(struct vfsspi_device_data *vfsspi_device,
					size_t len)
{
	int    status = 0;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	struct spi_message m;
	struct spi_transfer t;

	pr_debug("vfsspi_writeSync\n");

	spi_message_init(&m);
	memset(&t, 0, sizeof(t));

	t.rx_buf = vfsspi_device->null_buffer;
	t.tx_buf = vfsspi_device->buffer;
	t.len = len;
	t.speed_hz = vfsspi_device->current_spi_speed;

	spi_message_add_tail(&t, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 0);
#endif
	status = spi_sync(vfsspi_device->spi, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 1);
#endif
	if (status == 0)
		status = m.actual_length;
	pr_debug("vfsspi_writeSync,length=%d\n", m.actual_length);
#endif
	return status;
}

/* Return no. of bytes read > 0. negative integer incase of error. */
static inline ssize_t vfsspi_readSync(struct vfsspi_device_data *vfsspi_device,
					size_t len)
{
	int    status = 0;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	struct spi_message m;
	struct spi_transfer t;

	pr_debug("vfsspi_readSync\n");

	spi_message_init(&m);
	memset(&t, 0x0, sizeof(t));

	memset(vfsspi_device->null_buffer, 0x0, len);
	t.tx_buf = vfsspi_device->null_buffer;
	t.rx_buf = vfsspi_device->buffer;
	t.len = len;
	t.speed_hz = vfsspi_device->current_spi_speed;

	spi_message_add_tail(&t, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 0);
#endif
	status = spi_sync(vfsspi_device->spi, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 1);
#endif
	if (status == 0)
		status = len;

	pr_debug("vfsspi_readSync,length=%d\n", len);
#endif
	return status;
}

static ssize_t vfsspi_write(struct file *filp, const char __user *buf,
			size_t count, loff_t *fPos)
{
	ssize_t               status = 0;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE	
	struct vfsspi_device_data *vfsspi_device = NULL;

	pr_debug("vfsspi_write\n");

	if (count > DEFAULT_BUFFER_SIZE || count <= 0)
		return -EMSGSIZE;

	vfsspi_device = filp->private_data;

	mutex_lock(&vfsspi_device->buffer_mutex);

	if (vfsspi_device->buffer) {
		unsigned long missing = 0;

		missing = copy_from_user(vfsspi_device->buffer, buf, count);

		if (missing == 0)
			status = vfsspi_writeSync(vfsspi_device, count);
		else
			status = -EFAULT;
	}

	mutex_unlock(&vfsspi_device->buffer_mutex);
#endif
	return status;
}

static ssize_t vfsspi_read(struct file *filp, char __user *buf,
			size_t count, loff_t *fPos)
{
	ssize_t                status    = 0;

	pr_debug("vfsspi_read\n");
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	struct vfsspi_device_data *vfsspi_device = NULL;
	if (count > DEFAULT_BUFFER_SIZE || count <= 0)
		return -EMSGSIZE;
	if (buf == NULL)
		return -EFAULT;


	vfsspi_device = filp->private_data;

	mutex_lock(&vfsspi_device->buffer_mutex);

	status  = vfsspi_readSync(vfsspi_device, count);


	if (status > 0) {
		unsigned long missing = 0;
		/* data read. Copy to user buffer.*/
		missing = copy_to_user(buf, vfsspi_device->buffer, status);

		if (missing == status) {
			pr_err("copy_to_user failed\n");
			/* Nothing was copied to user space buffer. */
			status = -EFAULT;
		} else {
			status = status - missing;
		}
	}

	mutex_unlock(&vfsspi_device->buffer_mutex);
#endif
	return status;
}

static int vfsspi_xfer(struct vfsspi_device_data *vfsspi_device,
			struct vfsspi_ioctl_transfer *tr)
{
	int status = 0;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	struct spi_message m;
	struct spi_transfer t;

	pr_debug("vfsspi_xfer\n");

	if (vfsspi_device == NULL || tr == NULL)
		return -EFAULT;

	if (tr->len > DEFAULT_BUFFER_SIZE || tr->len <= 0)
		return -EMSGSIZE;

	if (tr->tx_buffer != NULL) {

		if (copy_from_user(vfsspi_device->null_buffer,
				tr->tx_buffer, tr->len) != 0)
			return -EFAULT;
	}

	spi_message_init(&m);
	memset(&t, 0, sizeof(t));

	t.tx_buf = vfsspi_device->null_buffer;
	t.rx_buf = vfsspi_device->buffer;
	t.len = tr->len;
	t.speed_hz = vfsspi_device->current_spi_speed;

	spi_message_add_tail(&t, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 0);
#endif
	status = spi_sync(vfsspi_device->spi, &m);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 1);
#endif
	if (status == 0) {
		if (tr->rx_buffer != NULL) {
			unsigned missing = 0;

			missing = copy_to_user(tr->rx_buffer,
					       vfsspi_device->buffer, tr->len);

			if (missing != 0)
				tr->len = tr->len - missing;
		}
	}
	pr_debug("vfsspi_xfer,length=%d\n", tr->len);
#endif
	return status;

} /* vfsspi_xfer */

static int vfsspi_rw_spi_message(struct vfsspi_device_data *vfsspi_device,
				 unsigned long arg)
{
	struct vfsspi_ioctl_transfer   *dup  = NULL;
#ifdef VFSSPI_32BIT
    struct vfsspi_compat_ioctl_transfer   dup_compat;
#endif	
	dup = kmalloc(sizeof(struct vfsspi_ioctl_transfer), GFP_KERNEL);
	if (dup == NULL)
		return -ENOMEM;
#ifdef VFSSPI_32BIT
	if (copy_from_user(&dup_compat, (void __user *)arg,
			   sizeof(struct vfsspi_compat_ioctl_transfer)) != 0)  {
#else
	if (copy_from_user(dup, (void __user *)arg,
			   sizeof(struct vfsspi_ioctl_transfer)) != 0)  {
#endif
		return -EFAULT;
	} else {
		int err;
#ifdef VFSSPI_32BIT		
		dup->rx_buffer = (unsigned char *)(unsigned long)dup_compat.rx_buffer;
		dup->tx_buffer = (unsigned char *)(unsigned long)dup_compat.tx_buffer;
		dup->len = dup_compat.len;
#endif
		err = vfsspi_xfer(vfsspi_device, dup);
		if (err != 0) {
			kfree(dup);
			return err;
		}
	}
#ifdef VFSSPI_32BIT
    dup_compat.len = dup->len;
	if (copy_to_user((void __user *)arg, &dup_compat,
			 sizeof(struct vfsspi_compat_ioctl_transfer)) != 0){
#else
	if (copy_to_user((void __user *)arg, dup,
			 sizeof(struct vfsspi_ioctl_transfer)) != 0){
#endif
		kfree(dup);
		return -EFAULT;
	}
	kfree(dup);
	return 0;
}

static int vfsspi_set_clk(struct vfsspi_device_data *vfsspi_device,
			  unsigned long arg)
{
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	unsigned short clock = 0;
	struct spi_device *spidev = NULL;

	if (copy_from_user(&clock, (void __user *)arg,
			   sizeof(unsigned short)) != 0)
		return -EFAULT;

	spin_lock_irq(&vfsspi_device->vfs_spi_lock);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 0);
#endif
	spidev = spi_dev_get(vfsspi_device->spi);
#if DO_CHIP_SELECT
	gpio_set_value(vfsspi_device->cs_pin, 1);
#endif
	spin_unlock_irq(&vfsspi_device->vfs_spi_lock);
	if (spidev != NULL) {
		switch (clock) {
		case 0:	/* Running baud rate. */
			pr_debug("Running baud rate.\n");
			spidev->max_speed_hz = MAX_BAUD_RATE;
			vfsspi_device->current_spi_speed = MAX_BAUD_RATE;
			break;
		case 0xFFFF: /* Slow baud rate */
			pr_debug("slow baud rate.\n");
			spidev->max_speed_hz = SLOW_BAUD_RATE;
			vfsspi_device->current_spi_speed = SLOW_BAUD_RATE;
			break;
		default:
			pr_debug("baud rate is %d.\n", clock);
			vfsspi_device->current_spi_speed =
				clock * BAUD_RATE_COEF;
			if (vfsspi_device->current_spi_speed > MAX_BAUD_RATE)
				vfsspi_device->current_spi_speed =
					MAX_BAUD_RATE;
			spidev->max_speed_hz = vfsspi_device->current_spi_speed;
			break;
		}
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
		spi_dev_put(spidev);
#endif
	}
#endif
	return 0;
}

static int vfsspi_register_drdy_signal(struct vfsspi_device_data *vfsspi_device,
				       unsigned long arg)
{
	struct vfsspi_ioctl_register_signal usr_signal;
	if (copy_from_user(&usr_signal, (void __user *)arg, sizeof(usr_signal)) != 0) {
		pr_err("Failed copy from user.\n");
		return -EFAULT;
	} else {
		vfsspi_device->user_pid = usr_signal.user_pid;
		vfsspi_device->signal_id = usr_signal.signal_id;
	}
	return 0;
}

static irqreturn_t vfsspi_irq(int irq, void *context)
{
	struct vfsspi_device_data *vfsspi_device = context;

	/* Linux kernel is designed so that when you disable
	an edge-triggered interrupt, and the edge happens while
	the interrupt is disabled, the system will re-play the
	interrupt at enable time.
	Therefore, we are checking DRDY GPIO pin state to make sure
	if the interrupt handler has been called actually by DRDY
	interrupt and it's not a previous interrupt re-play */
	if (gpio_get_value(vfsspi_device->drdy_pin) == DRDY_ACTIVE_STATUS) {
		vfsspi_sendDrdyNotify(vfsspi_device);
	}

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	if (FPSENSOR_CTRL_SET_CHKIRQ_MAX <= sh_irq_cnt) {
		sh_irq_cnt = 1;
	}
	else {
		sh_irq_cnt += 1;
	}
#endif /*CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE*/

	return IRQ_HANDLED;
}

static int vfsspi_sendDrdyEventFd(struct vfsspi_device_data *vfsSpiDev)
{
    struct task_struct *t;
    struct file *efd_file = NULL;
    struct eventfd_ctx *efd_ctx = NULL;	int ret = 0;

    pr_debug("vfsspi_sendDrdyEventFd\n");

    if (vfsSpiDev->user_pid != 0) {
        rcu_read_lock();
        /* find the task_struct associated with userpid */
        pr_debug("Searching task with PID=%08x\n", vfsSpiDev->user_pid);
        t = pid_task(find_pid_ns(vfsSpiDev->user_pid, &init_pid_ns),
            PIDTYPE_PID);
        if (t == NULL) {
            pr_debug("No such pid\n");
            rcu_read_unlock();
            return -ENODEV;
        }
        efd_file = fcheck_files(t->files, vfsSpiDev->signal_id);
        rcu_read_unlock();

        if (efd_file == NULL) {
            pr_debug("No such efd_file\n");
            return -ENODEV;
        }
        
        efd_ctx = eventfd_ctx_fileget(efd_file);
        if (efd_ctx == NULL) {
            pr_debug("eventfd_ctx_fileget is failed\n");
            return -ENODEV;
        }

        /* notify DRDY eventfd to user process */
        eventfd_signal(efd_ctx, 1);

        /* Release eventfd context */
        eventfd_ctx_put(efd_ctx);
    }

    return ret;
}

static int vfsspi_sendDrdyNotify(struct vfsspi_device_data *vfsSpiDev)
{
    int ret = 0;
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	wake_lock_timeout(&vfsSpiDev->ttw_wl, msecs_to_jiffies(SHFP_TTW_HOLD_TIME));
#endif
    if (vfsSpiDev->drdy_ntf_type == VFSSPI_DRDY_NOTIFY_TYPE_EVENTFD) {
        ret = vfsspi_sendDrdyEventFd(vfsSpiDev);
    } else {
        ret = vfsspi_send_drdy_signal(vfsSpiDev);
    }

    return ret;
}

static int vfsspi_enableIrq(struct vfsspi_device_data *vfsspi_device)
{
	pr_debug("vfsspi_enableIrq\n");

#if CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	if (sh_force_poweroff) {
		pr_debug("sh_force_poweroff enabled\n");
		return -EINVAL;
	}
#endif

	if (vfsspi_device->is_drdy_irq_enabled == DRDY_IRQ_ENABLE) {
		pr_debug("DRDY irq already enabled\n");
		return -EINVAL;
	}

#if CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	enable_irq_wake(gpio_irq);
#else
	enable_irq(gpio_irq);
#endif
	vfsspi_device->is_drdy_irq_enabled = DRDY_IRQ_ENABLE;

	return 0;
}

static int vfsspi_disableIrq(struct vfsspi_device_data *vfsspi_device)
{
	pr_debug("vfsspi_disableIrq\n");

	if (vfsspi_device->is_drdy_irq_enabled == DRDY_IRQ_DISABLE) {
		pr_debug("DRDY irq already disabled\n");
		return -EINVAL;
	}

#if CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	disable_irq_wake(gpio_irq);
#else
	disable_irq_nosync(gpio_irq);
#endif
	vfsspi_device->is_drdy_irq_enabled = DRDY_IRQ_DISABLE;

	return 0;
}
static int vfsspi_set_drdy_int(struct vfsspi_device_data *vfsspi_device,
			       unsigned long arg)
{
	unsigned short drdy_enable_flag;
	if (copy_from_user(&drdy_enable_flag, (void __user *)arg,
			   sizeof(drdy_enable_flag)) != 0) {
		pr_err("Failed copy from user.\n");
		return -EFAULT;
	}
	if (drdy_enable_flag == 0)
			vfsspi_disableIrq(vfsspi_device);
	else {
			vfsspi_enableIrq(vfsspi_device);
			/* Workaround the issue where the system
			  misses DRDY notification to host when
			  DRDY pin was asserted before enabling
			  device.*/
			if (gpio_get_value(vfsspi_device->drdy_pin) ==
				DRDY_ACTIVE_STATUS) {
				vfsspi_sendDrdyNotify(vfsspi_device);
			}
	}
	return 0;
}

static void vfsspi_hardReset(struct vfsspi_device_data *vfsspi_device)
{
	int ret;
	pr_debug("vfsspi_hardReset\n");

	if (vfsspi_device != NULL) {
		gpio_set_value(vfsspi_device->sleep_pin, 0);
		mdelay(1);
		ret = vfsspi_power_ctrl(vfsspi_device, 0);
		if (ret < 0) {
			pr_err("%s POWER_OFF fail.\n", __func__);
		}
		mdelay(10);
		ret = vfsspi_power_ctrl(vfsspi_device, 1);
		if (ret < 0) {
			pr_err("%s POWER_ON fail.\n", __func__);
		}
		gpio_set_value(vfsspi_device->sleep_pin, 1);
		mdelay(5);
	}
}


static void vfsspi_suspend(struct vfsspi_device_data *vfsspi_device)
{
	pr_debug("vfsspi_suspend\n");

	if (vfsspi_device != NULL) {
		spin_lock(&vfsspi_device->vfs_spi_lock);
		gpio_set_value(vfsspi_device->sleep_pin, 0);
		spin_unlock(&vfsspi_device->vfs_spi_lock);
	}
}

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS
static ssize_t shfpsensor_check_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vfsspi_device_data *vfsspi_device = dev_get_drvdata(dev);
	int ret;

	pr_debug("%s sh_check_show.\n", __func__);

	vfsspi_disableIrq(vfsspi_device);
	ret = vfsspi_power_ctrl(vfsspi_device, 0);
	if (ret < 0) {
		pr_err("%s POWER_OFF fail.\n", __func__);
	}
	vfsspi_device->sh_check_poweroff_result = ret;
	sh_force_poweroff = 1;

	return snprintf(buf, PAGE_SIZE, "POWER_ON : %s, POWER_OFF : %s\n",
		(vfsspi_device->sh_check_poweron_result == 0) ? "OK" : "NG",
		(vfsspi_device->sh_check_poweroff_result == 0) ? "OK" : "NG"
		);
}

static ssize_t shfpsensor_check_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t size)
{
	int ret = 0;
	int func_ret = size;
	struct vfsspi_device_data *vfsspi_device = dev_get_drvdata(dev);

	pr_debug("shfpsensor_check_store\n");

	if (sysfs_streq(buf, "POWER_ON")) {
		ret = vfsspi_power_ctrl(vfsspi_device, 1);
		if (ret < 0) {
			pr_err("%s POWER_ON fail.\n", __func__);
		}
		vfsspi_device->sh_check_poweron_result = ret;
		vfsspi_enableIrq(vfsspi_device);
	}
	else if (sysfs_streq(buf, "POWER_OFF")) {
		vfsspi_disableIrq(vfsspi_device);
		ret = vfsspi_power_ctrl(vfsspi_device, 0);
		if (ret < 0) {
			pr_err("%s POWER_OFF fail.\n", __func__);
		}
		vfsspi_device->sh_check_poweroff_result = ret;
	}
	else {
		pr_err("%s : Unknown Command : %s\n", __func__, buf);
	}

	return func_ret;
}

static ssize_t shfpsensor_reset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vfsspi_device_data *vfsspi_device = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "RESET : %s\n",
		(vfsspi_device->sh_check_reset_result == 0) ? "OK" : "NG"
		);
}

static ssize_t shfpsensor_reset_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t size)
{
	struct vfsspi_device_data *vfsspi_device = dev_get_drvdata(dev);

	pr_debug("shfpsensor_reset_store\n");

	if (sysfs_streq(buf, "RESET")) {
		vfsspi_hardReset(vfsspi_device);
		vfsspi_device->sh_check_reset_result = 0;
	}
	else {
		pr_err("%s : Unknown Command : %s\n", __func__, buf);
	}

	return size;
}

static DEVICE_ATTR(fpsensor_check, S_IRUGO | S_IWUSR | S_IWGRP,
	shfpsensor_check_show, shfpsensor_check_store);

static DEVICE_ATTR(fpsensor_reset, S_IRUGO | S_IWUSR | S_IWGRP,
	shfpsensor_reset_show, shfpsensor_reset_store);

static struct device_attribute *fp_attrs[] = {
	&dev_attr_fpsensor_check,
	&dev_attr_fpsensor_reset,
	NULL,
};
#endif	/* CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS */

static long vfsspi_ioctl(struct file *filp, unsigned int cmd,
			unsigned long arg)
{
	int ret_val = 0;
	struct vfsspi_device_data *vfsspi_device = NULL;

	pr_debug("vfsspi_ioctl\n");

	if (_IOC_TYPE(cmd) != VFSSPI_IOCTL_MAGIC) {
		pr_err("invalid magic. cmd=0x%X Received=0x%X Expected=0x%X\n",
			cmd, _IOC_TYPE(cmd), VFSSPI_IOCTL_MAGIC);
		return -ENOTTY;
	}

	vfsspi_device = filp->private_data;
	mutex_lock(&vfsspi_device->buffer_mutex);
	switch (cmd) {
	case VFSSPI_IOCTL_DEVICE_RESET:
		pr_debug("VFSSPI_IOCTL_DEVICE_RESET:\n");
		vfsspi_hardReset(vfsspi_device);
		break;
	case VFSSPI_IOCTL_DEVICE_SUSPEND:
	{
		pr_debug("VFSSPI_IOCTL_DEVICE_SUSPEND:\n");
		vfsspi_suspend(vfsspi_device);
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
		ret_val = vfsspi_power_ctrl(vfsspi_device, 0);
#endif
		break;
	}		
	case VFSSPI_IOCTL_RW_SPI_MESSAGE:
		pr_debug("VFSSPI_IOCTL_RW_SPI_MESSAGE");
		ret_val = vfsspi_rw_spi_message(vfsspi_device, arg);
		break;
	case VFSSPI_IOCTL_SET_CLK:
		pr_debug("VFSSPI_IOCTL_SET_CLK\n");
		ret_val = vfsspi_set_clk(vfsspi_device, arg);
		break;
	case VFSSPI_IOCTL_REGISTER_DRDY_SIGNAL:
		pr_debug("VFSSPI_IOCTL_REGISTER_DRDY_SIGNAL\n");
		ret_val = vfsspi_register_drdy_signal(vfsspi_device, arg);
		break;
	case VFSSPI_IOCTL_SET_DRDY_INT:
		pr_debug("VFSSPI_IOCTL_SET_DRDY_INT\n");
		ret_val = vfsspi_set_drdy_int(vfsspi_device, arg);
		break;
	case VFSSPI_IOCTL_SELECT_DRDY_NTF_TYPE:
        {
            vfsspi_iocSelectDrdyNtfType_t drdyTypes;

            pr_debug("VFSSPI_IOCTL_SELECT_DRDY_NTF_TYPE\n");

            if (copy_from_user(&drdyTypes, (void __user *)arg,
                sizeof(vfsspi_iocSelectDrdyNtfType_t)) != 0) {
                    pr_debug("copy from user failed.\n");
                    ret_val = -EFAULT;
            } else {
                if (0 != (drdyTypes.supportedTypes & VFSSPI_DRDY_NOTIFY_TYPE_EVENTFD)) {
                    vfsspi_device->drdy_ntf_type = VFSSPI_DRDY_NOTIFY_TYPE_EVENTFD;
                } else {
                    vfsspi_device->drdy_ntf_type = VFSSPI_DRDY_NOTIFY_TYPE_SIGNAL;
                }
                drdyTypes.selectedType = vfsspi_device->drdy_ntf_type;
                if (copy_to_user((void __user *)arg, &(drdyTypes),
                    sizeof(vfsspi_iocSelectDrdyNtfType_t)) == 0) {
                        ret_val = 0;
                } else {
                    pr_debug("copy to user failed\n");
                }
            }
            break;
        }
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	case VFSSPI_IOCTL_DEVICE_POWER_CTRL:
		pr_debug("VFSSPI_IOCTL_DEVICE_POWER_CTRL --- arg[%ld]\n", arg);
		ret_val = vfsspi_power_ctrl(vfsspi_device, arg);
		break;
	case VFSSPI_IOCTL_SET_CHKIRQ:
		pr_debug("VFSSPI_IOCTL_SET_CHKIRQ --- arg[%ld]\n", arg);
		if ((FPSENSOR_CTRL_SET_CHKIRQ_MIN > arg) ||
			(FPSENSOR_CTRL_SET_CHKIRQ_MAX < arg)) {
			ret_val = -EFAULT;
		}
		else {
			sh_irq_cnt = arg;
		}
		break;
	case VFSSPI_IOCTL_GET_CHKIRQ:
		pr_debug("VFSSPI_IOCTL_GET_CHKIRQ\n");
		ret_val = (long)sh_irq_cnt;
		break;
#endif /*CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE*/
	default:
		ret_val = -EFAULT;
		break;
	}
	mutex_unlock(&vfsspi_device->buffer_mutex);
	return ret_val;
}

static int vfsspi_open(struct inode *inode, struct file *filp)
{
	struct vfsspi_device_data *vfsspi_device = NULL;
	int status = -ENXIO;

	pr_debug("vfsspi_open\n");

	mutex_lock(&device_list_mutex);

	list_for_each_entry(vfsspi_device, &device_list, device_entry) {
		if (vfsspi_device->devt == inode->i_rdev) {
			status = 0;
			break;
		}
	}

	if (status == 0) {
		mutex_lock(&vfsspi_device->kernel_lock);
		if (vfsspi_device->is_opened != 0) {
			status = -EBUSY;
			pr_err("vfsspi_open: is_opened != 0, -EBUSY");
			goto vfsspi_open_out;
		}
		vfsspi_device->user_pid = 0;
        vfsspi_device->drdy_ntf_type = VFSSPI_DRDY_NOTIFY_TYPE_SIGNAL;
		if (vfsspi_device->buffer != NULL) {
			pr_err("vfsspi_open: buffer != NULL");
			goto vfsspi_open_out;
		}
		vfsspi_device->null_buffer =
			kmalloc(DEFAULT_BUFFER_SIZE, GFP_KERNEL);
		if (vfsspi_device->null_buffer == NULL) {
			status = -ENOMEM;
			pr_err("vfsspi_open: null_buffer == NULL, -ENOMEM");
			goto vfsspi_open_out;
		}
		vfsspi_device->buffer =
			kmalloc(DEFAULT_BUFFER_SIZE, GFP_KERNEL);
		if (vfsspi_device->buffer == NULL) {
			status = -ENOMEM;
			kfree(vfsspi_device->null_buffer);
			pr_err("vfsspi_open: buffer == NULL, -ENOMEM");
			goto vfsspi_open_out;
		}
		vfsspi_device->is_opened = 1;
		filp->private_data = vfsspi_device;
		nonseekable_open(inode, filp);

vfsspi_open_out:
		mutex_unlock(&vfsspi_device->kernel_lock);
	}
	mutex_unlock(&device_list_mutex);
	return status;
}


static int vfsspi_release(struct inode *inode, struct file *filp)
{
	struct vfsspi_device_data *vfsspi_device = NULL;
	int                   status     = 0;

	pr_debug("vfsspi_release\n");

	mutex_lock(&device_list_mutex);
	vfsspi_device = filp->private_data;
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	status = vfsspi_power_ctrl(vfsspi_device, 0);
	if (status < 0) {
		pr_err("%s POWER_OFF fail.\n", __func__);
	}
#endif

	filp->private_data = NULL;
	vfsspi_device->is_opened = 0;
	if (vfsspi_device->buffer != NULL) {
		kfree(vfsspi_device->buffer);
		vfsspi_device->buffer = NULL;
	}

	if (vfsspi_device->null_buffer != NULL) {
		kfree(vfsspi_device->null_buffer);
		vfsspi_device->null_buffer = NULL;
	}

	mutex_unlock(&device_list_mutex);
	return status;
}

/* file operations associated with device */
static const struct file_operations vfsspi_fops = {
	.owner   = THIS_MODULE,
	.write   = vfsspi_write,
	.read    = vfsspi_read,
	.unlocked_ioctl   = vfsspi_ioctl,
	.open    = vfsspi_open,
	.release = vfsspi_release,
};

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
static int vfsspi_probe(struct platform_device *spi)
#else
static int vfsspi_probe(struct spi_device *spi)
#endif
{
	int status = 0;
	struct vfsspi_device_data *vfsspi_device;
	struct device *dev;

	pr_info("vfsspi_probe\n");

	vfsspi_device = kzalloc(sizeof(*vfsspi_device), GFP_KERNEL);

	if (vfsspi_device == NULL)
		return -ENOMEM;

	/* Initialize driver data. */
	vfsspi_device->current_spi_speed = SLOW_BAUD_RATE;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	vfsspi_device->spi = spi;
#else
	wake_lock_init(&vfsspi_device->ttw_wl, WAKE_LOCK_SUSPEND, "shfp_wake_lock");
#endif

	spin_lock_init(&vfsspi_device->vfs_spi_lock);
	mutex_init(&vfsspi_device->buffer_mutex);
	mutex_init(&vfsspi_device->kernel_lock);

	INIT_LIST_HEAD(&vfsspi_device->device_entry);

	if (vfsspi_device == NULL) {
		status = -EFAULT;
		goto vfsspi_probe_drdy_failed;
	}

	vfsspi_device->drdy_pin  = VFSSPI_DRDY_PIN;
	vfsspi_device->sleep_pin = VFSSPI_SLEEP_PIN;

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	vfsspi_device->shfp_vcc_supply = regulator_get(&spi->dev, "shfp-spi-vcc");
	if (IS_ERR(vfsspi_device->shfp_vcc_supply)) {
		pr_err("regulator_get failed!");
	}
	vfsspi_device->reguletor_on = 0;
#endif

	if (gpio_request(vfsspi_device->drdy_pin, "vfsspi_drdy") < 0) {
		status = -EBUSY;
		goto vfsspi_probe_drdy_failed;
	}

	if (gpio_request(vfsspi_device->sleep_pin, "vfsspi_sleep")) {
		status = -EBUSY;
		goto vfsspi_probe_sleep_failed;
	}

#if DO_CHIP_SELECT
	pr_debug("HANDLING CHIP SELECT");
	vfsspi_device->cs_pin  = VFSSPI_CS_PIN;
	if (gpio_request(vfsspi_device->cs_pin, "vfsspi_cs") < 0) {
		status = -EBUSY;
		goto vfsspi_probe_cs_failed;
	}
	status = gpio_direction_output(vfsspi_device->cs_pin, 1);
	if (status < 0) {
		pr_err("gpio_direction_input CS failed\n");
		status = -EBUSY;
		goto vfsspi_probe_gpio_init_failed;
	}
	gpio_set_value(vfsspi_device->cs_pin, 1);
#endif

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	status = gpio_direction_output(vfsspi_device->sleep_pin, 0);
#else
	status = gpio_direction_output(vfsspi_device->sleep_pin, 1);
#endif
	if (status < 0) {
		pr_err("gpio_direction_output SLEEP failed\n");
		status = -EBUSY;
		goto vfsspi_probe_gpio_init_failed;
	}

	status = gpio_direction_input(vfsspi_device->drdy_pin);
	if (status < 0) {
		pr_err("gpio_direction_input DRDY failed\n");
		status = -EBUSY;
		goto vfsspi_probe_gpio_init_failed;
	}

	gpio_irq = gpio_to_irq(vfsspi_device->drdy_pin);

	if (gpio_irq < 0) {
		pr_err("gpio_to_irq failed\n");
		status = -EBUSY;
		goto vfsspi_probe_gpio_init_failed;
	}

	if (request_irq(gpio_irq, vfsspi_irq, IRQF_TRIGGER_RISING,
			"vfsspi_irq", vfsspi_device) < 0) {
		pr_err("request_irq failed\n");
		status = -EBUSY;
		goto vfsspi_probe_irq_failed;
	}

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	sh_irq_cnt = 0;
#endif /*CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE*/

    vfsspi_device->is_drdy_irq_enabled = DRDY_IRQ_ENABLE;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	spi->bits_per_word = BITS_PER_WORD;
	spi->max_speed_hz = MAX_BAUD_RATE;
	spi->mode = SPI_MODE_0;

	status = spi_setup(spi);
#endif

	mutex_lock(&device_list_mutex);
	/* Create device node */
	/* register major number for character device */
	status = alloc_chrdev_region(&(vfsspi_device->devt),
				     0, 1, VALIDITY_PART_NAME);
	if (status < 0) {
		pr_err("alloc_chrdev_region failed\n");
		goto vfsspi_probe_alloc_chardev_failed;
	}

	cdev_init(&(vfsspi_device->cdev), &vfsspi_fops);
	vfsspi_device->cdev.owner = THIS_MODULE;
	status = cdev_add(&(vfsspi_device->cdev), vfsspi_device->devt, 1);
	if (status < 0) {
		pr_err("cdev_add failed\n");
		unregister_chrdev_region(vfsspi_device->devt, 1);
		goto vfsspi_probe_cdev_add_failed;
	}

	vfsspi_device_class = class_create(THIS_MODULE, "validity_fingerprint");

	if (IS_ERR(vfsspi_device_class)) {
		pr_err("vfsspi_init: class_create() is failed - unregister chrdev.\n");
		cdev_del(&(vfsspi_device->cdev));
		unregister_chrdev_region(vfsspi_device->devt, 1);
		status = PTR_ERR(vfsspi_device_class);
		goto vfsspi_probe_class_create_failed;
	}

	dev = device_create(vfsspi_device_class, &spi->dev,
			    vfsspi_device->devt, vfsspi_device, "vfsspi");
	status = IS_ERR(dev) ? PTR_ERR(dev) : 0;
	if (status == 0)
		list_add(&vfsspi_device->device_entry, &device_list);
	mutex_unlock(&device_list_mutex);

	if (status != 0)
		goto vfsspi_probe_failed;
#ifndef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	spi_set_drvdata(spi, vfsspi_device);
#endif

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS
	vfsspi_device->sh_check_poweron_result = 0xFFFF;
	vfsspi_device->sh_check_poweroff_result = 0xFFFF;
	vfsspi_device->sh_check_reset_result = 0xFFFF;

	status = shfpsensor_register(vfsspi_device->fp_device,
		vfsspi_device, fp_attrs, "fingerprint");
	if (status) {
		pr_err("%s sysfs register failed\n", __func__);
		goto vfsspi_probe_failed;
	}
#endif	/* CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS */

	pr_info("vfsspi_probe successful");

	return 0;

vfsspi_probe_failed:
vfsspi_probe_class_create_failed:
	cdev_del(&(vfsspi_device->cdev));
vfsspi_probe_cdev_add_failed:
	unregister_chrdev_region(vfsspi_device->devt, 1);
vfsspi_probe_alloc_chardev_failed:
vfsspi_probe_irq_failed:
	free_irq(gpio_irq, vfsspi_device);
vfsspi_probe_gpio_init_failed:
#if DO_CHIP_SELECT
		gpio_free(vfsspi_device->cs_pin);
vfsspi_probe_cs_failed:
#endif
	gpio_free(vfsspi_device->sleep_pin);
vfsspi_probe_sleep_failed:
	gpio_free(vfsspi_device->drdy_pin);
vfsspi_probe_drdy_failed:
	kfree(vfsspi_device);
	mutex_destroy(&vfsspi_device->buffer_mutex);
	mutex_destroy(&vfsspi_device->kernel_lock);
	pr_err("vfsspi_probe failed!!\n");
	return status;
}

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
static int vfsspi_remove(struct platform_device *spi)
{
	int status = 0;

	struct vfsspi_device_data *vfsspi_device = NULL;

	pr_debug("vfsspi_remove\n");

	if (vfsspi_device != NULL) {
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS
		shfpsensor_unregister(vfsspi_device->fp_device, fp_attrs);
#endif	/* CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE_SYSFS */

		spin_lock_irq(&vfsspi_device->vfs_spi_lock);
		spin_unlock_irq(&vfsspi_device->vfs_spi_lock);

		mutex_lock(&device_list_mutex);

		free_irq(gpio_irq, vfsspi_device);
#if DO_CHIP_SELECT
		gpio_free(vfsspi_device->cs_pin);
#endif
		gpio_free(vfsspi_device->sleep_pin);
		gpio_free(vfsspi_device->drdy_pin);

		/* Remove device entry. */
		list_del(&vfsspi_device->device_entry);
		device_destroy(vfsspi_device_class, vfsspi_device->devt);
		class_destroy(vfsspi_device_class);
		cdev_del(&(vfsspi_device->cdev));
		unregister_chrdev_region(vfsspi_device->devt, 1);

		mutex_destroy(&vfsspi_device->buffer_mutex);
		mutex_destroy(&vfsspi_device->kernel_lock);
		wake_lock_destroy(&vfsspi_device->ttw_wl);
		kfree(vfsspi_device);
		mutex_unlock(&device_list_mutex);
	}

	return status;
}
#else
static int vfsspi_remove(struct spi_device *spi)
{
	int status = 0;

	struct vfsspi_device_data *vfsspi_device = NULL;

	pr_debug("vfsspi_remove\n");
	vfsspi_device = spi_get_drvdata(spi);

	if (vfsspi_device != NULL) {
		spin_lock_irq(&vfsspi_device->vfs_spi_lock);
		vfsspi_device->spi = NULL;
		spi_set_drvdata(spi, NULL);
		spin_unlock_irq(&vfsspi_device->vfs_spi_lock);

		mutex_lock(&device_list_mutex);

		free_irq(gpio_irq, vfsspi_device);
#if DO_CHIP_SELECT
		gpio_free(vfsspi_device->cs_pin);
#endif
		gpio_free(vfsspi_device->sleep_pin);
		gpio_free(vfsspi_device->drdy_pin);

		/* Remove device entry. */
		list_del(&vfsspi_device->device_entry);
		device_destroy(vfsspi_device_class, vfsspi_device->devt);
		class_destroy(vfsspi_device_class);
		cdev_del(&(vfsspi_device->cdev));
		unregister_chrdev_region(vfsspi_device->devt, 1);

		mutex_destroy(&vfsspi_device->buffer_mutex);
		mutex_destroy(&vfsspi_device->kernel_lock);

		kfree(vfsspi_device);
		mutex_unlock(&device_list_mutex);
	}

	return status;
}
#endif

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
struct platform_driver vfsspi_spi = {
	.driver = {
		.name  = VALIDITY_PART_NAME,
		.owner = THIS_MODULE,
		.of_match_table = validity_metallica_table,
	},
		.probe  = vfsspi_probe,
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
		.remove = vfsspi_remove,
#else
		.remove = __devexit_p(vfsspi_remove),
#endif
};
#else
struct spi_driver vfsspi_spi = {
	.driver = {
		.name  = VALIDITY_PART_NAME,
		.owner = THIS_MODULE,
		.of_match_table = validity_metallica_table,
	},
		.probe  = vfsspi_probe,
		.remove = __devexit_p(vfsspi_remove),
};
#endif

static int __init vfsspi_init(void)
{
	int status = 0;

	pr_debug("vfsspi_init\n");

#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	status = platform_driver_register(&vfsspi_spi);
#else
	status = spi_register_driver(&vfsspi_spi);
#endif
	if (status < 0) {
		pr_err("vfsspi_init: spi_register_driver() is failed - unregister chrdev.\n");
		return status;
	}
	pr_debug("init is successful\n");

	return status;
}

static void __exit vfsspi_exit(void)
{
	pr_debug("vfsspi_exit\n");
#ifdef CONFIG_SENSORS_FPRINT_SH_CUSTOMIZE
	platform_driver_unregister(&vfsspi_spi);
#else
	spi_unregister_driver(&vfsspi_spi);
#endif
}

module_init(vfsspi_init);
module_exit(vfsspi_exit);

MODULE_DESCRIPTION("Validity FPS sensor");
MODULE_LICENSE("GPL");
