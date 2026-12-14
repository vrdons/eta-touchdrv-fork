#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/hid.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/usb.h>
#include <linux/usb/input.h>
#include <linux/wait.h>

#include "OpticalDrv.h"

#define DRIVER_NAME                     "Optical touch device"
#define OPTICAL_MINOR_BASE              0
#define OPTICAL_DEFAULT_MAX_PACKET_SIZE 64
#define OPTICAL_RX_RING_SIZE            16
#define OPTICAL_READ_TIMEOUT_MS         100

#define err(format, arg...) \
    printk(KERN_ERR KBUILD_MODNAME ": " format "\n", ##arg)
#define info(format, arg...) \
    printk(KERN_INFO KBUILD_MODNAME ": " format "\n", ##arg)

typedef struct _device_context_pool
{
    char name[128];
    char class_name[32];
    char phys[64];
}
device_context_pool;

typedef struct _device_context
{
    struct kref kref;
    struct usb_device *usb_device;
    struct input_dev *input_dev;
    int pipe_input;
    unsigned char pipe_interval;
    const struct optical_variant *variant;
    struct usb_class_driver class;

    struct urb *interrupt_urb;

    spinlock_t lock;
    wait_queue_head_t read_wait;

    unsigned char *ongoing_buffer;
    dma_addr_t ongoing_buffer_dma;

    unsigned int max_packet_size;
    unsigned int buffer_capacity;
    unsigned char *rx_storage;
    unsigned int rx_lengths[OPTICAL_RX_RING_SIZE];
    unsigned int rx_head;
    unsigned int rx_tail;
    unsigned int rx_count;
    unsigned long active_touch_slots;

    bool char_dev_open;
    bool urb_submitted;
    bool input_device_open;
    bool disconnected;

    device_context_pool pool;
}
device_context;

static const struct optical_variant variant_touch2 = {
    .device_node_format = "IRTouchOptical%03d",
    .touch_point_count = 2,
};

static const struct optical_variant variant_touch4 = {
    .device_node_format = "OtdUsbRaw%03d",
    .touch_point_count = 10,
};

static const struct usb_device_id dev_table[] =
{
    { USB_DEVICE(0x6615, 0x0084), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x6615, 0x0085), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x6615, 0x0086), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x6615, 0x0087), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x6615, 0x0088), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x6615, 0x0c20), .driver_info = (kernel_ulong_t)&variant_touch2 },
    { USB_DEVICE(0x2621, 0x2201), .driver_info = (kernel_ulong_t)&variant_touch4 },
    { USB_DEVICE(0x2621, 0x4501), .driver_info = (kernel_ulong_t)&variant_touch4 },
    {}
};

static struct usb_driver optical_driver;
static DEFINE_MUTEX(optical_file_lock);

static void optical_rx_reset_locked(device_context *optical)
{
    optical->rx_head = 0;
    optical->rx_tail = 0;
    optical->rx_count = 0;
}

static void optical_delete(struct kref *kref)
{
    device_context *optical = container_of(kref, device_context, kref);

    if (optical->interrupt_urb != NULL)
    {
        usb_free_urb(optical->interrupt_urb);
    }
    if (optical->ongoing_buffer != NULL && optical->usb_device != NULL)
    {
        usb_free_coherent(optical->usb_device, optical->buffer_capacity,
                          optical->ongoing_buffer, optical->ongoing_buffer_dma);
    }
    if (optical->usb_device != NULL)
    {
        usb_put_dev(optical->usb_device);
    }
    kfree(optical->rx_storage);
    kfree(optical);
}

static int submit_urb(device_context *optical, gfp_t gfp_mask)
{
    int retval;

    retval = usb_submit_urb(optical->interrupt_urb, gfp_mask);
    if (retval != 0)
    {
        err("%s: usb_submit_urb failed: %d", __func__, retval);
    }
    return retval;
}

static void cancel_urb(device_context *optical)
{
    usb_kill_urb(optical->interrupt_urb);
}

static bool optical_has_active_consumer(const device_context *optical)
{
    return READ_ONCE(optical->char_dev_open) ||
           READ_ONCE(optical->input_device_open);
}

static int optical_ensure_urb_started(device_context *optical, gfp_t gfp_mask)
{
    int retval;

    mutex_lock(&optical_file_lock);
    if (optical->disconnected)
    {
        mutex_unlock(&optical_file_lock);
        return -ENODEV;
    }
    if (optical->urb_submitted)
    {
        mutex_unlock(&optical_file_lock);
        return 0;
    }
    WRITE_ONCE(optical->urb_submitted, true);
    retval = submit_urb(optical, gfp_mask);
    if (retval != 0)
    {
        WRITE_ONCE(optical->urb_submitted, false);
    }
    mutex_unlock(&optical_file_lock);
    return retval;
}

static void optical_maybe_stop_urb(device_context *optical)
{
    mutex_lock(&optical_file_lock);
    if (!optical->disconnected && optical->urb_submitted &&
        !optical_has_active_consumer(optical))
    {
        WRITE_ONCE(optical->urb_submitted, false);
        cancel_urb(optical);
    wake_up_interruptible_all(&optical->read_wait);
    }
    mutex_unlock(&optical_file_lock);
}

static ssize_t optical_read(struct file *filp, char __user *buffer,
                            size_t count, loff_t *ppos)
{
    device_context *optical;
    unsigned char stack_buffer[OPTICAL_DEFAULT_MAX_PACKET_SIZE];
    unsigned char *local_buffer = stack_buffer;
    unsigned int packet_len = 0;
    long wait_res;
    ssize_t ret;

    optical = filp->private_data;
    if (optical == NULL || READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }
    if (count == 0)
    {
        return 0;
    }

    if (optical->buffer_capacity > sizeof(stack_buffer))
    {
        local_buffer = kmalloc(optical->buffer_capacity, GFP_KERNEL);
        if (local_buffer == NULL)
        {
            return -ENOMEM;
        }
    }

    for (;;)
    {
        bool has_packet = false;

        /* copy_to_user can sleep, so dequeue into a local buffer under lock */
        spin_lock_irq(&optical->lock);
        if (optical->rx_count > 0)
        {
            const unsigned char *src =
                optical->rx_storage + (optical->rx_tail * optical->buffer_capacity);

            packet_len = optical->rx_lengths[optical->rx_tail];
            optical->rx_tail = (optical->rx_tail + 1) % OPTICAL_RX_RING_SIZE;
            optical->rx_count--;
            if (count > packet_len)
            {
                count = packet_len;
            }
            memcpy(local_buffer, src, count);
            has_packet = true;
        }
        spin_unlock_irq(&optical->lock);

        if (has_packet)
        {
            break;
        }

        if (READ_ONCE(optical->disconnected))
        {
            ret = -ENODEV;
            goto out;
        }
        if (filp->f_flags & O_NONBLOCK)
        {
            ret = -EAGAIN;
            goto out;
        }

        wait_res = wait_event_interruptible_timeout(
            optical->read_wait,
            READ_ONCE(optical->rx_count) > 0 || READ_ONCE(optical->disconnected),
            msecs_to_jiffies(OPTICAL_READ_TIMEOUT_MS));
        if (READ_ONCE(optical->disconnected))
        {
            ret = -ENODEV;
            goto out;
        }
        if (wait_res == 0)
        {
            ret = 0;
            goto out;
        }
        if (wait_res < 0)
        {
            ret = wait_res;
            goto out;
        }
    }

    if (copy_to_user(buffer, local_buffer, count) != 0)
    {
        ret = -EFAULT;
        goto out;
    }
    ret = count;

out:
    if (local_buffer != stack_buffer)
    {
        kfree(local_buffer);
    }
    return ret;
}

static __poll_t optical_poll(struct file *filp, poll_table *wait)
{
    device_context *optical = filp->private_data;
    __poll_t mask = 0;

    if (optical == NULL || READ_ONCE(optical->disconnected))
    {
        return EPOLLHUP | EPOLLERR;
    }

    poll_wait(filp, &optical->read_wait, wait);

    spin_lock_irq(&optical->lock);
    if (optical->rx_count > 0)
    {
        mask |= EPOLLIN | EPOLLRDNORM;
    }
    spin_unlock_irq(&optical->lock);

    if (READ_ONCE(optical->disconnected))
    {
        mask |= EPOLLHUP | EPOLLERR;
    }
    return mask;
}

static ssize_t optical_write(struct file *filp, const char __user *user_buffer,
                             size_t count, loff_t *ppos)
{
    device_context *optical = filp->private_data;

    if (optical == NULL || READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }
    return -EOPNOTSUPP;
}

static long set_report(device_context *optical, unsigned short length,
                       void const __user *data)
{
    void *kernel_data;
    int r;

    if (length < 1)
    {
        return -EINVAL;
    }
    if (READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }

    kernel_data = memdup_user(data, length);
    if (IS_ERR(kernel_data))
    {
        return PTR_ERR(kernel_data);
    }

    r = usb_control_msg(optical->usb_device,
                        usb_sndctrlpipe(optical->usb_device, 0),
                        0, 0x40, 0, 0, kernel_data, length, 1000);
    kfree(kernel_data);
    return r;
}

static long get_report(device_context *optical, unsigned short length,
                       void __user *data)
{
    void *kernel_data;
    int r;

    if (length < 1)
    {
        return -EINVAL;
    }
    if (READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }

    kernel_data = kmalloc(length, GFP_KERNEL);
    if (kernel_data == NULL)
    {
        return -ENOMEM;
    }

    r = usb_control_msg(optical->usb_device,
                        usb_rcvctrlpipe(optical->usb_device, 0),
                        0, 0xc0, 0, 0, kernel_data, length, 1000);
    if (r > 0)
    {
        if (copy_to_user(data, kernel_data, r) != 0)
        {
            kfree(kernel_data);
            return -EFAULT;
        }
    }

    kfree(kernel_data);
    return r;
}

static long sync_absolute_mouse(device_context *optical, unsigned short length,
                                void const __user *data)
{
    return 0;
}

static long sync_touch_points(device_context *optical,
                              const OpticalReportTouchPoint *touch_points,
                              size_t touch_point_count)
{
    size_t i;

    if (optical->input_dev == NULL)
    {
        return -ENODEV;
    }

    for (i = 0; i < touch_point_count; i++)
    {
        bool touched;

        if ((touch_points[i].state & OpticalReportTouchPointStateFlag_IsValid) == 0)
        {
            /* Daemons send partial updates; invalid slots mean no change. */
            continue;
        }

        input_mt_slot(optical->input_dev, i);

        touched = (touch_points[i].state & OpticalReportTouchPointStateFlag_IsTouched) != 0;
        input_mt_report_slot_state(optical->input_dev, MT_TOOL_FINGER, touched);

        if (touched)
        {
            optical->active_touch_slots |= BIT(i);
            input_report_abs(optical->input_dev, ABS_MT_TOUCH_MAJOR, touch_points[i].width);
            input_report_abs(optical->input_dev, ABS_MT_TOUCH_MINOR, touch_points[i].height);
            input_report_abs(optical->input_dev, ABS_MT_POSITION_X, touch_points[i].x);
            input_report_abs(optical->input_dev, ABS_MT_POSITION_Y, touch_points[i].y);
        }
        else
        {
            optical->active_touch_slots &= ~BIT(i);
        }
    }

    input_report_key(optical->input_dev, BTN_TOUCH, optical->active_touch_slots != 0);
    input_sync(optical->input_dev);
    return 0;
}

static void release_touch_points(device_context *optical)
{
    size_t i;

    if (optical == NULL || optical->input_dev == NULL)
    {
        return;
    }

    for (i = 0; i < optical->variant->touch_point_count; i++)
    {
        input_mt_slot(optical->input_dev, i);
        input_mt_report_slot_state(optical->input_dev, MT_TOOL_FINGER, false);
    }

    optical->active_touch_slots = 0;
    input_report_key(optical->input_dev, BTN_TOUCH, 0);
    input_sync(optical->input_dev);
}

static long sync_touch_report(device_context *optical, unsigned short length,
                              void const __user *data, size_t touch_point_count)
{
    OpticalReportTouchPoint points[OPTICAL_MAX_TOUCH_POINTS];
    size_t packet_size;
    size_t points_bytes;
    long ret;

    if (READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }
    if (touch_point_count == 0 || touch_point_count > OPTICAL_MAX_TOUCH_POINTS)
    {
        return -EINVAL;
    }

    packet_size = OPTICAL_TOUCH_PACKET_SIZE(touch_point_count);
    if (length < packet_size)
    {
        return -EINVAL;
    }

    points_bytes = touch_point_count * sizeof(OpticalReportTouchPoint);
    if (copy_from_user(points, data, points_bytes) != 0)
    {
        return -EFAULT;
    }

    ret = sync_touch_points(optical, points, touch_point_count);
    if (ret < 0)
    {
        return ret;
    }
    return (long)packet_size;
}

static long sync_keyboard(device_context *optical, unsigned short length,
                          void const __user *data)
{
    return 0;
}

static long sync_diagnosis(device_context *optical, unsigned short length,
                           void const __user *data)
{
    return 0;
}

static long sync_rawtouch(device_context *optical, unsigned short length,
                          void const __user *data)
{
    return 0;
}

static long sync_touch(device_context *optical, unsigned short length,
                       void const __user *data)
{
    return 0;
}

static long sync_virtualkey(device_context *optical, unsigned short length,
                            void const __user *data)
{
    return 0;
}

static long optical_unlocked_ioctl(struct file *filp, unsigned int ctl_code,
                                   unsigned long ctl_param)
{
    device_context *optical = filp->private_data;
    unsigned short length = ctl_code & OPTICAL_IOCTL_CODE_LENGTH_MASK;
    void __user *argp = (void __user *)ctl_param;

    if (optical == NULL || READ_ONCE(optical->disconnected))
    {
        return -ENODEV;
    }

    switch (ctl_code & OPTICAL_IOCTL_CODE_TYPE_MASK)
    {
    case OPTICAL_IOCTL_CODE_TYPE_SET_REPORT:
        return set_report(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_GET_REPORT:
        return get_report(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_ABSOLUTEMOUSE:
        return sync_absolute_mouse(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_SINGLETOUCH:
        return sync_touch_report(optical, length, argp, 1);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_MULTITOUCH:
        return sync_touch_report(optical, length, argp,
                                 optical->variant->touch_point_count);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_KEYBOARD:
        return sync_keyboard(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_DIAGNOSIS:
        return sync_diagnosis(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_RAWTOUCH:
        return sync_rawtouch(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_TOUCH:
        return sync_touch(optical, length, argp);
    case OPTICAL_IOCTL_CODE_TYPE_SYNC_VIRTUALKEY:
        return sync_virtualkey(optical, length, argp);
    default:
        return -ENOTTY;
    }
}

static int optical_open(struct inode *inode, struct file *filp)
{
    device_context *optical;
    struct usb_interface *interface;
    int retval;
    int subminor;

    subminor = iminor(inode);
    interface = usb_find_interface(&optical_driver, subminor);
    if (interface == NULL)
    {
        err("%s: interface ptr is NULL.", __func__);
        return -ENODEV;
    }

    optical = usb_get_intfdata(interface);
    if (optical == NULL)
    {
        return -ENODEV;
    }

    mutex_lock(&optical_file_lock);
    if (optical->disconnected)
    {
        mutex_unlock(&optical_file_lock);
        return -ENODEV;
    }
    if (optical->char_dev_open)
    {
        mutex_unlock(&optical_file_lock);
        return -EBUSY;
    }
    WRITE_ONCE(optical->char_dev_open, true);
    kref_get(&optical->kref);
    mutex_unlock(&optical_file_lock);

    spin_lock_irq(&optical->lock);
    optical_rx_reset_locked(optical);
    spin_unlock_irq(&optical->lock);

    filp->private_data = optical;

    retval = optical_ensure_urb_started(optical, GFP_KERNEL);
    if (retval == 0)
    {
        return 0;
    }

    filp->private_data = NULL;
    mutex_lock(&optical_file_lock);
    WRITE_ONCE(optical->char_dev_open, false);
    mutex_unlock(&optical_file_lock);
    kref_put(&optical->kref, optical_delete);
    return retval;
}

static int optical_release(struct inode *inode, struct file *filp)
{
    device_context *optical = filp->private_data;

    if (optical == NULL)
    {
        return 0;
    }

    filp->private_data = NULL;

    mutex_lock(&optical_file_lock);
    WRITE_ONCE(optical->char_dev_open, false);
    if (!optical->disconnected)
    {
        release_touch_points(optical);
    }
    mutex_unlock(&optical_file_lock);

    optical_maybe_stop_urb(optical);
    kref_put(&optical->kref, optical_delete);
    return 0;
}

static const struct file_operations optical_fops =
{
    .owner = THIS_MODULE,
    .read = optical_read,
    .write = optical_write,
    .poll = optical_poll,
    .unlocked_ioctl = optical_unlocked_ioctl,
    .open = optical_open,
    .release = optical_release,
};

static void on_interrupt(struct urb *interrupt_urb)
{
    device_context *optical = interrupt_urb->context;
    unsigned long flags;
    bool has_data = false;

    switch (interrupt_urb->status)
    {
    case -ECONNRESET:
    case -ENOENT:
    case -ESHUTDOWN:
        return;
    default:
        break;
    }

    spin_lock_irqsave(&optical->lock, flags);
    if (interrupt_urb->status == 0 && interrupt_urb->actual_length > 0)
    {
        unsigned int length = min_t(unsigned int, interrupt_urb->actual_length,
                                    optical->buffer_capacity);
        unsigned char *dst =
            optical->rx_storage + (optical->rx_head * optical->buffer_capacity);

        memcpy(dst, optical->ongoing_buffer, length);
        optical->rx_lengths[optical->rx_head] = length;
        optical->rx_head = (optical->rx_head + 1) % OPTICAL_RX_RING_SIZE;
        if (optical->rx_count == OPTICAL_RX_RING_SIZE)
        {
            optical->rx_tail = (optical->rx_tail + 1) % OPTICAL_RX_RING_SIZE;
        }
        else
        {
            optical->rx_count++;
        }
        has_data = true;
    }
    spin_unlock_irqrestore(&optical->lock, flags);

    if (has_data)
    {
        wake_up_interruptible(&optical->read_wait);
    }

    if (READ_ONCE(optical->disconnected) || !READ_ONCE(optical->urb_submitted) ||
        !optical_has_active_consumer(optical))
    {
        return;
    }

    if (submit_urb(optical, GFP_ATOMIC) != 0)
    {
        WRITE_ONCE(optical->urb_submitted, false);
    }
}

static int optical_open_device(struct input_dev *input_dev)
{
    device_context *optical = input_get_drvdata(input_dev);

    info("%s", __func__);

    mutex_lock(&optical_file_lock);
    WRITE_ONCE(optical->input_device_open, true);
    mutex_unlock(&optical_file_lock);

    return optical_ensure_urb_started(optical, GFP_KERNEL);
}

static void optical_close_device(struct input_dev *input_dev)
{
    device_context *optical = input_get_drvdata(input_dev);

    info("%s", __func__);

    mutex_lock(&optical_file_lock);
    WRITE_ONCE(optical->input_device_open, false);
    if (!optical->disconnected)
    {
        release_touch_points(optical);
    }
    mutex_unlock(&optical_file_lock);

    optical_maybe_stop_urb(optical);
}

static int device_context_init(device_context *obj, struct usb_interface *intf)
{
    const struct usb_host_interface *alt = intf->cur_altsetting;
    const struct usb_endpoint_descriptor *ep_found = NULL;
    int i;

    obj->usb_device = usb_get_dev(interface_to_usbdev(intf));

    for (i = 0; i < alt->desc.bNumEndpoints; i++)
    {
        const struct usb_endpoint_descriptor *ep = &alt->endpoint[i].desc;

        if (usb_endpoint_is_int_in(ep))
        {
            ep_found = ep;
            break;
        }
        if (ep_found == NULL && usb_endpoint_dir_in(ep))
        {
            ep_found = ep;
        }
    }

    if (ep_found == NULL)
    {
        return -ENODEV;
    }

    obj->pipe_input = usb_rcvintpipe(obj->usb_device, ep_found->bEndpointAddress);
    obj->max_packet_size = usb_endpoint_maxp(ep_found);
    if (obj->max_packet_size == 0)
    {
        obj->max_packet_size = OPTICAL_DEFAULT_MAX_PACKET_SIZE;
    }
    obj->pipe_interval = ep_found->bInterval ? ep_found->bInterval : 1;
    return 0;
}

static int input_dev_init(struct input_dev *obj, device_context *optical,
                          struct usb_device *usb_device, struct device *parent)
{
    device_context_pool *pool = &optical->pool;

    if (usb_device->manufacturer != NULL)
    {
        strscpy(pool->name, usb_device->manufacturer, sizeof(pool->name));
    }
    else
    {
        pool->name[0] = '\0';
    }

    if (usb_device->product != NULL)
    {
        if (pool->name[0] != '\0')
        {
            strlcat(pool->name, " ", sizeof(pool->name));
        }
        strlcat(pool->name, usb_device->product, sizeof(pool->name));
    }

    if (pool->name[0] == '\0')
    {
        snprintf(pool->name, sizeof(pool->name),
                 "Optical touch device %04x:%04x",
                 le16_to_cpu(usb_device->descriptor.idVendor),
                 le16_to_cpu(usb_device->descriptor.idProduct));
    }

    usb_make_path(usb_device, pool->phys, sizeof(pool->phys));
    strlcat(pool->phys, "/input0", sizeof(pool->phys));

    obj->name = pool->name;
    obj->phys = pool->phys;

    usb_to_input_id(usb_device, &obj->id);
    obj->dev.parent = parent;
    obj->open = optical_open_device;
    obj->close = optical_close_device;

    __set_bit(EV_SYN, obj->evbit);
    __set_bit(EV_KEY, obj->evbit);
    __set_bit(EV_ABS, obj->evbit);
    __set_bit(BTN_TOUCH, obj->keybit);

    input_set_abs_params(obj, ABS_MT_PRESSURE, 0, 1, 0, 0);
    input_set_abs_params(obj, ABS_MT_POSITION_X, 0, 32767, 0, 0);
    input_set_abs_params(obj, ABS_MT_POSITION_Y, 0, 32767, 0, 0);
    input_set_abs_params(obj, ABS_MT_TOUCH_MAJOR, 0, 32767, 0, 0);
    input_set_abs_params(obj, ABS_MT_TOUCH_MINOR, 0, 32767, 0, 0);

    return input_mt_init_slots(obj, optical->variant->touch_point_count,
                               INPUT_MT_DIRECT);
}

static int optical_probe(struct usb_interface *intf,
                         const struct usb_device_id *id)
{
    device_context *optical;
    int retval;

    if (id == NULL || id->driver_info == 0)
    {
        return -ENODEV;
    }

    optical = kzalloc(sizeof(*optical), GFP_KERNEL);
    if (optical == NULL)
    {
        err("%s: Out of memory.", __func__);
        return -ENOMEM;
    }

    kref_init(&optical->kref);
    spin_lock_init(&optical->lock);
    init_waitqueue_head(&optical->read_wait);

    optical->variant = (const struct optical_variant *)id->driver_info;
    snprintf(optical->pool.class_name, sizeof(optical->pool.class_name),
             "%s", optical->variant->device_node_format);
    optical->class.name = optical->pool.class_name;
    optical->class.fops = &optical_fops;
    optical->class.minor_base = OPTICAL_MINOR_BASE;

    retval = device_context_init(optical, intf);
    if (retval != 0)
    {
        err("%s: No interrupt IN endpoint found.", __func__);
        goto err_put_kref;
    }

    optical->buffer_capacity = optical->max_packet_size;
    optical->rx_storage = kcalloc(OPTICAL_RX_RING_SIZE,
                                  optical->buffer_capacity, GFP_KERNEL);
    if (optical->rx_storage == NULL)
    {
        retval = -ENOMEM;
        goto err_put_kref;
    }

    optical->ongoing_buffer = usb_alloc_coherent(optical->usb_device,
                                                 optical->buffer_capacity,
                                                 GFP_KERNEL,
                                                 &optical->ongoing_buffer_dma);
    if (optical->ongoing_buffer == NULL)
    {
        retval = -ENOMEM;
        goto err_put_kref;
    }

    optical->interrupt_urb = usb_alloc_urb(0, GFP_KERNEL);
    if (optical->interrupt_urb == NULL)
    {
        retval = -ENOMEM;
        goto err_put_kref;
    }

    usb_fill_int_urb(optical->interrupt_urb, optical->usb_device,
                     optical->pipe_input, optical->ongoing_buffer,
                     optical->buffer_capacity, on_interrupt, optical,
                     optical->pipe_interval);
    optical->interrupt_urb->transfer_dma = optical->ongoing_buffer_dma;
    optical->interrupt_urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

    optical->input_dev = input_allocate_device();
    if (optical->input_dev == NULL)
    {
        retval = -ENOMEM;
        goto err_put_kref;
    }

    retval = input_dev_init(optical->input_dev, optical,
                            optical->usb_device, &intf->dev);
    if (retval != 0)
    {
        input_free_device(optical->input_dev);
        optical->input_dev = NULL;
        goto err_put_kref;
    }

    input_set_drvdata(optical->input_dev, optical);
    retval = input_register_device(optical->input_dev);
    if (retval != 0)
    {
        optical->input_dev = NULL;
        goto err_put_kref;
    }

    usb_set_intfdata(intf, optical);
    msleep(500);

    retval = usb_register_dev(intf, &optical->class);
    if (retval != 0)
    {
        usb_set_intfdata(intf, NULL);
        cancel_urb(optical);
    wake_up_interruptible_all(&optical->read_wait);
        input_unregister_device(optical->input_dev);
        optical->input_dev = NULL;
        goto err_put_kref;
    }

    return 0;

err_put_kref:
    kref_put(&optical->kref, optical_delete);
    return retval;
}

static void optical_disconnect(struct usb_interface *intf)
{
    device_context *optical = usb_get_intfdata(intf);
    struct input_dev *input_dev;

    if (optical == NULL)
    {
        return;
    }

    usb_deregister_dev(intf, &optical->class);
    usb_set_intfdata(intf, NULL);

    mutex_lock(&optical_file_lock);
    WRITE_ONCE(optical->disconnected, true);
    WRITE_ONCE(optical->urb_submitted, false);
    WRITE_ONCE(optical->input_device_open, false);
    release_touch_points(optical);
    input_dev = optical->input_dev;
    optical->input_dev = NULL;
    mutex_unlock(&optical_file_lock);

    cancel_urb(optical);
    wake_up_interruptible_all(&optical->read_wait);

    if (input_dev != NULL)
    {
        input_unregister_device(input_dev);
    }

    kref_put(&optical->kref, optical_delete);
}

static struct usb_driver optical_driver =
{
    .name = DRIVER_NAME,
    .probe = optical_probe,
    .disconnect = optical_disconnect,
    .id_table = dev_table,
};

module_usb_driver(optical_driver);

MODULE_DESCRIPTION("USB driver for Optical touch screen");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Optical touch screen");
MODULE_DEVICE_TABLE(usb, dev_table);
