


#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/logging/log.h>

/* OpenAMP includes */
#include <openamp/open_amp.h>
#include <metal/sys.h>
#include <metal/io.h>
#include <resource_table.h>
#include <addr_translation.h>
#include <zephyr/drivers/ipm.h>

LOG_MODULE_REGISTER(mpu6050_openamp);

/* Constants from your openamp_rsc_table code */
#define SHM_DEVICE_NAME	"shm"
#define APP_TASK_STACK_SIZE 1024

#if !DT_HAS_CHOSEN(zephyr_ipc_shm)
#error "Sample requires definition of shared memory for rpmsg"
#endif

#if CONFIG_IPM_MAX_DATA_SIZE > 0
#define IPM_SEND(dev, w, id, d, s) ipm_send(dev, w, id, d, s)
#else
#define IPM_SEND(dev, w, id, d, s) ipm_send(dev, w, id, NULL, 0)
#endif

/* Device tree constants */
#define SHM_NODE		DT_CHOSEN(zephyr_ipc_shm)
#define SHM_START_ADDR	DT_REG_ADDR(SHM_NODE)
#define SHM_SIZE		DT_REG_SIZE(SHM_NODE)

static const struct device *const ipm_handle = DEVICE_DT_GET(DT_CHOSEN(zephyr_ipc));
static metal_phys_addr_t shm_physmap = SHM_START_ADDR;
static metal_phys_addr_t rsc_tab_physmap;
static struct metal_io_region shm_io_data;
static struct metal_io_region rsc_io_data;
static struct metal_io_region *shm_io = &shm_io_data;
static struct metal_io_region *rsc_io = &rsc_io_data;
static struct rpmsg_virtio_device rvdev;
static void *rsc_table;
static struct rpmsg_device *rpdev;
static struct rpmsg_endpoint sensor_ept;
static K_SEM_DEFINE(data_sem, 0, 1);
static K_SEM_DEFINE(rpmsg_ready_sem, 0, 1);

/* Thread for RPMsg management */
K_THREAD_STACK_DEFINE(thread_mng_stack, APP_TASK_STACK_SIZE);
static struct k_thread thread_mng_data;

/* Buffer for sending sensor data */
static char tx_buffer[256];

/* Forward declarations */
static int platform_init(void);
static struct rpmsg_device *platform_create_rpmsg_vdev(void);
static void platform_ipm_callback(const struct device *dev, void *context,
                                   uint32_t id, volatile void *data);
static int mailbox_notify(void *priv, uint32_t id);
static void new_service_cb(struct rpmsg_device *rdev, const char *name, uint32_t src);

static const char *now_str(void)
{
	static char buf[16]; /* ...HH:MM:SS.MMM */
	uint32_t now = k_uptime_get_32();
	unsigned int ms = now % MSEC_PER_SEC;
	unsigned int s;
	unsigned int min;
	unsigned int h;

	now /= MSEC_PER_SEC;
	s = now % 60U;
	now /= 60U;
	min = now % 60U;
	now /= 60U;
	h = now;

	snprintf(buf, sizeof(buf), "%u:%02u:%02u.%03u",
		 h, min, s, ms);
	return buf;
}

static int send_sensor_data(const char *data, size_t len)
{
	int ret;

	if (!rpdev || !sensor_ept.addr) {
		LOG_ERR("RPMsg not ready");
		return -1;
	}

	ret = rpmsg_send(&sensor_ept, data, len);
	if (ret < 0) {
		LOG_ERR("Failed to send sensor data: %d", ret);
	}

	return ret;
}

static void format_and_send_sensor_data(struct sensor_value *temp,
                                        struct sensor_value *accel,
                                        struct sensor_value *gyro)
{
	int len;

	/* Format as JSON for easy parsing on Linux */
	len = snprintf(tx_buffer, sizeof(tx_buffer),
	               "{\"timestamp\":\"%s\","
	               "\"temperature\":%g,"
	               "\"accel\":{\"x\":%f,\"y\":%f,\"z\":%f},"
	               "\"gyro\":{\"x\":%f,\"y\":%f,\"z\":%f}}\n",
	               now_str(),
	               sensor_value_to_double(temp),
	               sensor_value_to_double(&accel[0]),
	               sensor_value_to_double(&accel[1]),
	               sensor_value_to_double(&accel[2]),
	               sensor_value_to_double(&gyro[0]),
	               sensor_value_to_double(&gyro[1]),
	               sensor_value_to_double(&gyro[2]));

	send_sensor_data(tx_buffer, len);
}

static int process_mpu6050(const struct device *dev)
{
	struct sensor_value temperature;
	struct sensor_value accel[3];
	struct sensor_value gyro[3];
	int rc = sensor_sample_fetch(dev);

	if (rc == 0) {
		rc = sensor_channel_get(dev, SENSOR_CHAN_ACCEL_XYZ, accel);
	}
	if (rc == 0) {
		rc = sensor_channel_get(dev, SENSOR_CHAN_GYRO_XYZ, gyro);
	}
	if (rc == 0) {
		rc = sensor_channel_get(dev, SENSOR_CHAN_DIE_TEMP, &temperature);
	}
	if (rc == 0) {
		/* Also print locally for debugging */
		printf("[%s]:%g Cel, accel %f %f %f, gyro %f %f %f\n",
		       now_str(),
		       sensor_value_to_double(&temperature),
		       sensor_value_to_double(&accel[0]),
		       sensor_value_to_double(&accel[1]),
		       sensor_value_to_double(&accel[2]),
		       sensor_value_to_double(&gyro[0]),
		       sensor_value_to_double(&gyro[1]),
		       sensor_value_to_double(&gyro[2]));

		/* Send via RPMsg if ready */
		if (sensor_ept.addr != RPMSG_ADDR_ANY) {
			format_and_send_sensor_data(&temperature, accel, gyro);
		}
	} else {
		printf("sample fetch/get failed: %d\n", rc);
	}
	return rc;
}

#ifdef CONFIG_MPU6050_TRIGGER
static struct sensor_trigger trigger;

static void handle_mpu6050_drdy(const struct device *dev,
				const struct sensor_trigger *trig)
{
	int rc = process_mpu6050(dev);

	if (rc != 0) {
		printf("cancelling trigger due to failure: %d\n", rc);
		(void)sensor_trigger_set(dev, trig, NULL);
		return;
	}
}
#endif /* CONFIG_MPU6050_TRIGGER */

/* RPMsg callback for receiving commands from Linux */
static int sensor_rpmsg_callback(struct rpmsg_endpoint *ept, void *data,
                                 size_t len, uint32_t src, void *priv)
{
	LOG_INF("Received command from Linux: %.*s", (int)len, (char*)data);

	/* Example: handle simple commands */
	if (strncmp(data, "get_data", 8) == 0) {
		/* Trigger a manual read - you'll need to access the device */
		/* This is just an example - you might need to store dev pointer globally */
	}

	return RPMSG_SUCCESS;
}

/* RPMsg management task */
static void rpmsg_mng_task(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	int ret;

	LOG_INF("OpenAMP RPMsg manager started");

	/* Initialize platform */
	ret = platform_init();
	if (ret) {
		LOG_ERR("Failed to initialize platform");
		goto task_end;
	}

	/* Create RPMsg device */
	rpdev = platform_create_rpmsg_vdev();
	if (!rpdev) {
		LOG_ERR("Failed to create rpmsg virtio device");
		goto task_end;
	}

	/* Create endpoint for sensor data */
	ret = rpmsg_create_ept(&sensor_ept, rpdev, "rpmsg-tty",
	                       RPMSG_ADDR_ANY, RPMSG_ADDR_ANY,
	                       sensor_rpmsg_callback, NULL);
	if (ret) {
		LOG_ERR("Failed to create sensor endpoint: %d", ret);
		goto task_end;
	}

	LOG_INF("Sensor endpoint created, addr: 0x%04x", sensor_ept.addr);

	/* Signal that RPMsg is ready */
	k_sem_give(&rpmsg_ready_sem);

	/* Main loop - handle RPMsg notifications */
	while (1) {
		k_sem_take(&data_sem, K_FOREVER);
		rproc_virtio_notified(rvdev.vdev, VRING1_ID);
	}

task_end:
	LOG_ERR("RPMsg manager task ended");
}

/* Platform initialization functions (from your openamp_rsc_table code) */
static void platform_ipm_callback(const struct device *dev, void *context,
                                  uint32_t id, volatile void *data)
{
	k_sem_give(&data_sem);
}

int mailbox_notify(void *priv, uint32_t id)
{
	ARG_UNUSED(priv);
	IPM_SEND(ipm_handle, 0, id, &id, 4);
	return 0;
}

static int platform_init(void)
{
	int rsc_size;
	struct metal_init_params metal_params = METAL_INIT_DEFAULTS;
	int status;

	status = metal_init(&metal_params);
	if (status) {
		LOG_ERR("metal_init: failed: %d", status);
		return -1;
	}

	/* declare shared memory region */
	metal_io_init(shm_io, (void *)SHM_START_ADDR, &shm_physmap,
	              SHM_SIZE, -1, 0, addr_translation_get_ops(shm_physmap));

	/* declare resource table region */
	rsc_table_get(&rsc_table, &rsc_size);
	rsc_tab_physmap = (uintptr_t)rsc_table;
	metal_io_init(rsc_io, rsc_table, &rsc_tab_physmap,
	              rsc_size, -1, 0, NULL);

	/* setup IPM */
	if (!device_is_ready(ipm_handle)) {
		LOG_ERR("IPM device is not ready");
		return -1;
	}

	ipm_register_callback(ipm_handle, platform_ipm_callback, NULL);
	status = ipm_set_enabled(ipm_handle, 1);
	if (status) {
		LOG_ERR("ipm_set_enabled failed");
		return -1;
	}

	return 0;
}

static struct rpmsg_device *platform_create_rpmsg_vdev(void)
{
	struct fw_rsc_vdev_vring *vring_rsc;
	struct virtio_device *vdev;
	int ret;

	vdev = rproc_virtio_create_vdev(VIRTIO_DEV_DEVICE, VDEV_ID,
	                                 rsc_table_to_vdev(rsc_table),
	                                 rsc_io, NULL, mailbox_notify, NULL);
	if (!vdev) {
		LOG_ERR("failed to create vdev");
		return NULL;
	}

	/* wait master rpmsg init completion */
	rproc_virtio_wait_remote_ready(vdev);

	vring_rsc = rsc_table_get_vring0(rsc_table);
	ret = rproc_virtio_init_vring(vdev, 0, vring_rsc->notifyid,
	                               (void *)vring_rsc->da, rsc_io,
	                               vring_rsc->num, vring_rsc->align);
	if (ret) {
		LOG_ERR("failed to init vring 0");
		goto failed;
	}

	vring_rsc = rsc_table_get_vring1(rsc_table);
	ret = rproc_virtio_init_vring(vdev, 1, vring_rsc->notifyid,
	                               (void *)vring_rsc->da, rsc_io,
	                               vring_rsc->num, vring_rsc->align);
	if (ret) {
		LOG_ERR("failed to init vring 1");
		goto failed;
	}

	ret = rpmsg_init_vdev(&rvdev, vdev, new_service_cb, shm_io, NULL);
	if (ret) {
		LOG_ERR("failed rpmsg_init_vdev");
		goto failed;
	}

	return rpmsg_virtio_get_rpmsg_device(&rvdev);

failed:
	rproc_virtio_remove_vdev(vdev);
	return NULL;
}

static void new_service_cb(struct rpmsg_device *rdev, const char *name, uint32_t src)
{
	LOG_INF("New service notification: %s, src 0x%04x", name, src);
}

int main(void)
{
	const struct device *const mpu6050 = DEVICE_DT_GET_ONE(invensense_mpu6050);

	if (!device_is_ready(mpu6050)) {
		printf("Device %s is not ready\n", mpu6050->name);
		return 0;
	}

	printf("MPU6050 sensor found, starting OpenAMP...\n");

	/* Start RPMsg manager thread */
	k_thread_create(&thread_mng_data, thread_mng_stack,
	                 APP_TASK_STACK_SIZE,
	                 rpmsg_mng_task,
	                 NULL, NULL, NULL,
	                 K_PRIO_COOP(8), 0, K_NO_WAIT);

	/* Wait for RPMsg to be ready */
	k_sem_take(&rpmsg_ready_sem, K_SECONDS(10));

	printf("OpenAMP ready, starting sensor sampling...\n");

#ifdef CONFIG_MPU6050_TRIGGER
	trigger = (struct sensor_trigger) {
		.type = SENSOR_TRIG_DATA_READY,
		.chan = SENSOR_CHAN_ALL,
	};
	if (sensor_trigger_set(mpu6050, &trigger,
			       handle_mpu6050_drdy) < 0) {
		printf("Cannot configure trigger\n");
		return 0;
	}
	printf("Configured for triggered sampling.\n");

	/* triggered runs with its own thread after exit */
	k_sleep(K_FOREVER);

#else
	/* Polling mode */
	while (1) {
		int rc = process_mpu6050(mpu6050);

		if (rc != 0) {
			break;
		}
		k_sleep(K_SECONDS(2));
	}
#endif

	return 0;
}
