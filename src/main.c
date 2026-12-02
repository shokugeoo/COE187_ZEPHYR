
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <stdint.h>

#define TRIG_NODE DT_PATH(zephyr_user)

#define TRIG_PIN GPIO_DT_SPEC_GET(TRIG_NODE, trig_gpios)
#define ECHO_PIN GPIO_DT_SPEC_GET(TRIG_NODE, echo_gpios)

#define ECHO_TIMEOUT_US 30000
#define SENSOR_INTERVAL_MS 500

static const struct gpio_dt_spec trig = TRIG_PIN;
static const struct gpio_dt_spec echo = ECHO_PIN;

static int ultrasonic_init(void)
{
    int ret;

    if (!gpio_is_ready_dt(&trig)) {
        printk("TRIG GPIO device not ready!\n");
        return -1;
    }

    if (!gpio_is_ready_dt(&echo)) {
        printk("ECHO GPIO device not ready!\n");
        return -1;
    }

    ret = gpio_pin_configure_dt(&trig, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        printk("Failed to configure TRIG!\n");
        return ret;
    }

    ret = gpio_pin_configure_dt(&echo, GPIO_INPUT);
    if (ret < 0) {
        printk("Failed to configure ECHO!\n");
        return ret;
    }

    return 0;
}

static int ultrasonic_read_distance(uint32_t *distance_x100)
{
    uint32_t start_cycles;
    uint32_t pulse_start;
    uint32_t pulse_end;
    uint64_t pulse_us;
    int level;

    /* Generate the 10 us trigger pulse */
    gpio_pin_set_dt(&trig, 0);
    k_busy_wait(2);

    gpio_pin_set_dt(&trig, 1);
    k_busy_wait(10);

    gpio_pin_set_dt(&trig, 0);

    /* Wait for ECHO to become HIGH */
    start_cycles = k_cycle_get_32();

    while (1) {
        level = gpio_pin_get_dt(&echo);

        if (level < 0) {
            return -1;
        }

        if (level == 1) {
            break;
        }

        if (k_cyc_to_us_floor64(
                k_cycle_get_32() - start_cycles) > ECHO_TIMEOUT_US) {
            return -1;
        }
    }

    /* Record the beginning of the ECHO pulse */
    pulse_start = k_cycle_get_32();

    /* Wait for ECHO to become LOW */
    while (1) {
        level = gpio_pin_get_dt(&echo);

        if (level < 0) {
            return -1;
        }

        if (level == 0) {
            break;
        }

        if (k_cyc_to_us_floor64(
                k_cycle_get_32() - pulse_start) > ECHO_TIMEOUT_US) {
            return -1;
        }
    }

    pulse_end = k_cycle_get_32();

    /* Convert hardware cycles to microseconds */
    pulse_us = k_cyc_to_us_floor64(pulse_end - pulse_start);

    /* Distance in hundredths of a centimeter */
    *distance_x100 = (uint32_t)((pulse_us * 343U + 100U) / 200U);

    return 0;
}

int main(void)
{
    uint32_t distance_x100;

    if (ultrasonic_init() < 0) {
        printk("HC-SR04 initialization failed!\n");
        return 0;
    }

    printk("\n");
    printk("HC-SR04 Ultrasonic Sensor - Zephyr RTOS\n");
    printk("ESP32 DevKit V1\n");
    printk("TRIG: GPIO5 | ECHO: GPIO18\n");
    printk("Starting distance measurement...\n\n");

    while (1) {
        if (ultrasonic_read_distance(&distance_x100) == 0) {
            printk("Distance: %u.%02u cm\n",
                   (unsigned int)(distance_x100 / 100U),
                   (unsigned int)(distance_x100 % 100U));
        } else {
            printk("No object detected or timeout!\n");
        }

        k_msleep(SENSOR_INTERVAL_MS);
    }

    return 0;
}
