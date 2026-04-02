/***********************************************************************************
 * File: bmp180_driver.c
 *
 * Description:
 *  Custom Linux I2C driver for BMP180 pressure & temperature sensor.
 *
 * Features:
 *  - Reads calibration data from sensor EEPROM
 *  - Computes temperature and pressure
 *  - Exposes values via sysfs:
 *      /sys/bus/i2c/devices/<bus>-<addr>/temp
 *      /sys/bus/i2c/devices/<bus>-<addr>/pressure
 *
 * Flow:
 *  DTS → I2C device → driver match → probe()
 *      → read calibration → create sysfs
 *      → user reads → driver talks to sensor
 **************************************************************************************/

#include <linux/module.h>     /* module macros */
#include <linux/i2c.h>        /* I2C subsystem */
#include <linux/of.h>         /* device tree */
#include <linux/delay.h>      /* msleep */

/* ===================== STEP 1: REGISTER DEFINITIONS ===================== */

/* BMP180 internal register map */
#define BMP180_CHIP_ID_REG  0xD0
#define BMP180_CTRL_REG     0xF4
#define BMP180_DATA_REG     0xF6

/* Commands to start conversion */
#define BMP180_TEMP_CMD     0x2E
#define BMP180_PRESS_CMD    0x34

/* ===================== STEP 2: DRIVER PRIVATE DATA ===================== */

struct bmp180_data {
    struct i2c_client *client;   			/* I2C handle */

    /* Calibration values (from datasheet EEPROM) */
    s16 AC1, AC2, AC3, B1, B2, MB, MC, MD;  		/* signed */
    u16 AC4, AC5, AC6;                      		/* unsigned */

    int B5; 						/* intermediate temperature value used for pressure */
};

/* ===================== STEP 3: I2C HELPER ===================== */

/*
 * Read 16-bit value from sensor (big-endian)
 */
static int bmp180_read16(struct i2c_client *client, u8 reg)
{
    int msb = i2c_smbus_read_byte_data(client, reg);
    int lsb = i2c_smbus_read_byte_data(client, reg + 1);

    return (msb << 8) | lsb;
}

/* ===================== STEP 4: READ CALIBRATION ===================== */

/*
 * Read calibration constants from sensor EEPROM
 * These values are required for compensation formulas
 */
static void bmp180_read_calib(struct bmp180_data *data)
{
    struct i2c_client *c = data->client;

    data->AC1 = bmp180_read16(c, 0xAA);
    data->AC2 = bmp180_read16(c, 0xAC);
    data->AC3 = bmp180_read16(c, 0xAE);
    data->AC4 = bmp180_read16(c, 0xB0);
    data->AC5 = bmp180_read16(c, 0xB2);
    data->AC6 = bmp180_read16(c, 0xB4);
    data->B1  = bmp180_read16(c, 0xB6);
    data->B2  = bmp180_read16(c, 0xB8);
    data->MB  = bmp180_read16(c, 0xBA);
    data->MC  = bmp180_read16(c, 0xBC);
    data->MD  = bmp180_read16(c, 0xBE);
}

/* ===================== STEP 5: TEMPERATURE READ ===================== */

/*
 * Flow:
 * 1. Trigger measurement
 * 2. Wait for conversion
 * 3. Read raw data
 * 4. Apply calibration formula
 */
static int bmp180_read_temp(struct bmp180_data *data)
{
    struct i2c_client *c = data->client;

    /* STEP 5.1: Start temperature conversion */
    i2c_smbus_write_byte_data(c, BMP180_CTRL_REG, BMP180_TEMP_CMD);

    /* STEP 5.2: Wait for sensor */
    msleep(5);

    /* STEP 5.3: Read raw temperature */
    int UT = bmp180_read16(c, BMP180_DATA_REG);

    /* STEP 5.4: Apply compensation (datasheet formula) */
    int X1 = ((UT - data->AC6) * data->AC5) >> 15;
    int X2 = (data->MC << 11) / (X1 + data->MD);

    data->B5 = X1 + X2;

    /* STEP 5.5: Return temperature (0.1°C units) */
    return (data->B5 + 8) >> 4;
}

/* ===================== STEP 6: PRESSURE READ ===================== */

/*
 * Flow:
 * 1. Trigger pressure measurement
 * 2. Wait
 * 3. Read raw pressure
 * 4. Apply heavy compensation formula
 */
static int bmp180_read_pressure(struct bmp180_data *data)
{
    struct i2c_client *c = data->client;

    /* STEP 6.1: Start pressure conversion */
    i2c_smbus_write_byte_data(c, BMP180_CTRL_REG, BMP180_PRESS_CMD);

    msleep(8);

    /* STEP 6.2: Read raw pressure */
    int msb = i2c_smbus_read_byte_data(c, 0xF6);
    int lsb = i2c_smbus_read_byte_data(c, 0xF7);
    int xlsb = i2c_smbus_read_byte_data(c, 0xF8);

    int UP = ((msb << 16) | (lsb << 8) | xlsb) >> 8;

    /* STEP 6.3: Apply compensation formula */
    int B6 = data->B5 - 4000;

    int X1 = (data->B2 * (B6 * B6 >> 12)) >> 11;
    int X2 = data->AC2 * B6 >> 11;
    int X3 = X1 + X2;

    int B3 = (((data->AC1 * 4 + X3) + 2) >> 2);

    X1 = data->AC3 * B6 >> 13;
    X2 = (data->B1 * (B6 * B6 >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;

    unsigned int B4 = data->AC4 * (unsigned int)(X3 + 32768) >> 15;
    unsigned int B7 = ((unsigned int)UP - B3) * 50000;

    int p;

    if (B7 < 0x80000000)
        p = (B7 << 1) / B4;
    else
        p = (B7 / B4) << 1;

    X1 = (p >> 8) * (p >> 8);
    X1 = (X1 * 3038) >> 16;
    X2 = (-7357 * p) >> 16;

    return p + ((X1 + X2 + 3791) >> 4);
}

/* ===================== STEP 7: SYSFS INTERFACE ===================== */

/*
 * Called when user reads "temp"
 */
static ssize_t temp_show(struct device *dev,
                         struct device_attribute *attr, char *buf)
{
    struct bmp180_data *data = dev_get_drvdata(dev);

    int t = bmp180_read_temp(data);

    return sprintf(buf, "%d\n", t);
}
static DEVICE_ATTR_RO(temp);

/*
 * Called when user reads "pressure"
 */
static ssize_t pressure_show(struct device *dev,
                             struct device_attribute *attr, char *buf)
{
    struct bmp180_data *data = dev_get_drvdata(dev);

    int p = bmp180_read_pressure(data);

    return sprintf(buf, "%d\n", p);
}
static DEVICE_ATTR_RO(pressure);

/* Group attributes */
static struct attribute *bmp180_attrs[] = {
    &dev_attr_temp.attr,
    &dev_attr_pressure.attr,
    NULL,
};

static const struct attribute_group bmp180_group = {
    .attrs = bmp180_attrs,
};

/* ===================== STEP 8: PROBE ===================== */

/*
 * Called when device matches driver
 */
static int bmp180_probe(struct i2c_client *client)
{
    struct bmp180_data *data;

    /* STEP 8.1: Allocate memory */
    data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
    if (!data)
        return -ENOMEM;

    /* STEP 8.2: Store client */
    data->client = client;

    /* STEP 8.3: Attach private data */
    i2c_set_clientdata(client, data);

    /* STEP 8.4: Read calibration */
    bmp180_read_calib(data);

    /* STEP 8.5: Create sysfs */
    sysfs_create_group(&client->dev.kobj, &bmp180_group);

    dev_info(&client->dev, "BMP180 driver loaded\n");

    return 0;
}

/* ===================== STEP 9: REMOVE ===================== */

static void bmp180_remove(struct i2c_client *client)
{
    sysfs_remove_group(&client->dev.kobj, &bmp180_group);
}

/* ===================== STEP 10: DEVICE MATCH ===================== */

static const struct of_device_id bmp180_of_match[] = {
    { .compatible = "mycompany,bmp180" },
    {}
};
MODULE_DEVICE_TABLE(of, bmp180_of_match);

/* ===================== STEP 11: DRIVER STRUCT ===================== */

static struct i2c_driver bmp180_driver = {
    .driver = {
        .name = "bmp180_custom",
        .of_match_table = bmp180_of_match,
    },
    .probe = bmp180_probe,
    .remove = bmp180_remove,
};

/* ===================== STEP 12: REGISTER DRIVER ===================== */

module_i2c_driver(bmp180_driver);

MODULE_LICENSE("GPL");
