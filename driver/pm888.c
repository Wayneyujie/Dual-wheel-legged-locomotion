// SPDX-License-Identifier: GPL-2.0-only
// SPDX-FileCopyrightText: Copyright (c) 2015-2024, NVIDIA CORPORATION & AFFILIATES. All rights reserved.
/*
 * nv_pm888.c - pm888 sensor driver
 *
 */

#include <nvidia/conftest.h>

#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>

#include <media/tegra_v4l2_camera.h>
#include <media/tegracam_core.h>

static const struct of_device_id pm888_of_match[] = {
	{ .compatible = "promi,pm888", },
	{ },
};
MODULE_DEVICE_TABLE(of, pm888_of_match);

static const u32 ctrl_cid_list[] = {
	TEGRA_CAMERA_CID_GAIN,
	TEGRA_CAMERA_CID_EXPOSURE,
	TEGRA_CAMERA_CID_FRAME_RATE,
	TEGRA_CAMERA_CID_SENSOR_MODE_ID,
};

struct pm888 {
	struct i2c_client		*i2c_client;
	struct v4l2_subdev		*subdev;
	u16				fine_integ_time;
	u32				frame_length;
	struct camera_common_data	*s_data;
	struct tegracam_device		*tc_dev;
};

static const struct regmap_config sensor_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_RBTREE,
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 4, 0)
	.use_single_rw = true,
#else
	.use_single_read = true,
	.use_single_write = true,
#endif
};

static int pm888_set_group_hold(struct tegracam_device *tc_dev, bool val)
{
	/* pm888 does not support group hold */
	return 0;
}

static int pm888_set_gain(struct tegracam_device *tc_dev, s64 val)
{
	return 0;
}

static int pm888_set_frame_rate(struct tegracam_device *tc_dev, s64 val)
{
	return 0;
}

static int pm888_set_exposure(struct tegracam_device *tc_dev, s64 val)
{
	return 0;
}

static struct tegracam_ctrl_ops pm888_ctrl_ops = {
	.numctrls = ARRAY_SIZE(ctrl_cid_list),
	.ctrl_cid_list = ctrl_cid_list,
	.set_gain = pm888_set_gain,
	.set_exposure = pm888_set_exposure,
	.set_frame_rate = pm888_set_frame_rate,
	.set_group_hold = pm888_set_group_hold,
};

static int pm888_power_on(struct camera_common_data *s_data)
{
	return 0;
}

static int pm888_power_off(struct camera_common_data *s_data)
{
	return 0;
}

static int pm888_power_put(struct tegracam_device *tc_dev)
{
	return 0;
}

static int pm888_power_get(struct tegracam_device *tc_dev)
{
	return 0;
}

static struct camera_common_pdata *pm888_parse_dt(
	struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct device_node *np = dev->of_node;
	struct camera_common_pdata *board_priv_pdata;
	const struct of_device_id *match;

	if (!np)
		return NULL;

	match = of_match_device(pm888_of_match, dev);
	if (!match) {
		dev_err(dev, "Failed to find matching dt id\n");
		return NULL;
	}

	board_priv_pdata = devm_kzalloc(dev,
		sizeof(*board_priv_pdata), GFP_KERNEL);
	if (!board_priv_pdata)
		return NULL;

	return board_priv_pdata;
}

static int pm888_set_mode(struct tegracam_device *tc_dev)
{
	return 0;
}

static int pm888_start_streaming(struct tegracam_device *tc_dev)
{
    return 0;
}

static int pm888_stop_streaming(struct tegracam_device *tc_dev)
{
	return 0;
}

static const int pm888_20fps[] = {
	20,
};

static const int pm888_30fps[] = {
	30,
};

static const struct camera_common_frmfmt pm888_8mp_frmfmt[] = {
	{{3840, 2160},	pm888_20fps, 1, 0, 0}
};

static const struct camera_common_frmfmt pm888_3mp_frmfmt[] = {
	{{1920, 1536},	pm888_30fps, 1, 0, 0}
};

static struct camera_common_sensor_ops pm888_common_ops = {
	.numfrmfmts = ARRAY_SIZE(pm888_8mp_frmfmt),
	.frmfmt_table = pm888_8mp_frmfmt,
	.power_on = pm888_power_on,
	.power_off = pm888_power_off,
	// .write_reg = pm888_write_reg,
	// .read_reg = pm888_read_reg,
	.parse_dt = pm888_parse_dt,
	.power_get = pm888_power_get,
	.power_put = pm888_power_put,
	.set_mode = pm888_set_mode,
	.start_streaming = pm888_start_streaming,
	.stop_streaming = pm888_stop_streaming,
};

static void pm888_setfrmfmt(struct tegracam_device *tc_dev)
{
    struct device *dev = tc_dev->dev;
    struct device_node *np = dev->of_node;
    struct device_node *node = NULL;
    u32 value = 0;
    int err = 0;
    const char *active_w_str = NULL;

    dev_info(dev, "Setting frame format\n");
    /* Get mode0 node to read resolution */
	node = of_get_child_by_name(np, "mode0");
	if (!node) {
		dev_err(dev, "Failed to find mode0\n");
		return ;
	}

	/* Read active_w from mode0 - prefer string format for compatibility */
	err = of_property_read_string(node, "active_w", &active_w_str);
	if (!err) {
		err = kstrtouint(active_w_str, 10, &value);
		if (err) {
			dev_err(dev, "Failed to parse active_w string: %s\n", active_w_str);
			of_node_put(node);
			return;
		}
		dev_info(dev, "Read active_w as string: %s\n", active_w_str);
	} else {
		/* Fallback to numeric format */
		err = of_property_read_u32(node, "active_w", &value);
		if (err) {
			dev_err(dev, "Failed to read active_w\n");
			of_node_put(node);
			return;
		}
		dev_info(dev, "Read active_w as u32: %u\n", value);
	}

	of_node_put(node);

	dev_info(dev, "active_w = %u\n", value);

	if (value == pm888_8mp_frmfmt[0].size.width) {
	    tc_dev->sensor_ops->numfrmfmts = ARRAY_SIZE(pm888_8mp_frmfmt);
	    tc_dev->sensor_ops->frmfmt_table = pm888_8mp_frmfmt;
		dev_info(dev, "8MP mode selected\n");
	} else if (value == pm888_3mp_frmfmt[0].size.width) {
	    tc_dev->sensor_ops->numfrmfmts = ARRAY_SIZE(pm888_3mp_frmfmt);
	    tc_dev->sensor_ops->frmfmt_table = pm888_3mp_frmfmt;
		dev_info(dev, "3MP mode selected\n");
	} else {
		dev_warn(dev, "Unknown resolution %u, using default 8MP\n", value);
	}
}


static int pm888_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	dev_dbg(&client->dev, "%s:\n", __func__);

	return 0;
}

static const struct v4l2_subdev_internal_ops pm888_subdev_internal_ops = {
	.open = pm888_open,
};

#if defined(NV_I2C_DRIVER_STRUCT_PROBE_WITHOUT_I2C_DEVICE_ID_ARG) /* Linux 6.3 */
static int pm888_probe(struct i2c_client *client)
#else
static int pm888_probe(struct i2c_client *client,
	const struct i2c_device_id *id)
#endif
{
	struct device *dev = &client->dev;
	struct tegracam_device *tc_dev;
	struct pm888 *priv;
	int err;

	dev_dbg(dev, "probing v4l2 sensor at addr 0x%0x\n", client->addr);

	if (!IS_ENABLED(CONFIG_OF) || !client->dev.of_node)
		return -EINVAL;

	priv = devm_kzalloc(dev,
			sizeof(struct pm888), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	tc_dev = devm_kzalloc(dev,
			sizeof(struct tegracam_device), GFP_KERNEL);
	if (!tc_dev)
		return -ENOMEM;

	priv->i2c_client = tc_dev->client = client;
	tc_dev->dev = dev;
	strncpy(tc_dev->name, "pm888", sizeof(tc_dev->name));
	tc_dev->dev_regmap_config = &sensor_regmap_config;
	tc_dev->sensor_ops = &pm888_common_ops;
	tc_dev->v4l2sd_internal_ops = &pm888_subdev_internal_ops;
	tc_dev->tcctrl_ops = &pm888_ctrl_ops;

	pm888_setfrmfmt(tc_dev);
	err = tegracam_device_register(tc_dev);
	if (err) {
		dev_err(dev, "tegra camera driver registration failed\n");
		return err;
	}
	priv->tc_dev = tc_dev;
	priv->s_data = tc_dev->s_data;
	priv->subdev = &tc_dev->s_data->subdev;
	tegracam_set_privdata(tc_dev, (void *)priv);

	err = tegracam_v4l2subdev_register(tc_dev, true);
	if (err) {
		tegracam_device_unregister(tc_dev);
		dev_err(dev, "tegra camera subdev registration failed\n");
		return err;
	}

	dev_dbg(dev, "detected pm888 sensor\n");

	return 0;
}

#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
static int pm888_remove(struct i2c_client *client)
#else
static void pm888_remove(struct i2c_client *client)
#endif
{
	struct camera_common_data *s_data = to_camera_common_data(&client->dev);
	struct pm888 *priv;

	if (!s_data) {
		dev_err(&client->dev, "camera common data is NULL\n");
#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
		return -EINVAL;
#else
		return;
#endif
	}
	priv = (struct pm888 *)s_data->priv;

	tegracam_v4l2subdev_unregister(priv->tc_dev);
	tegracam_device_unregister(priv->tc_dev);

#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
	return 0;
#endif
}

static const struct i2c_device_id pm888_id[] = {
	{ "pm888", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pm888_id);

static struct i2c_driver pm888_i2c_driver = {
	.driver = {
		.name = "pm888",
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(pm888_of_match),
	},
	.probe = pm888_probe,
	.remove = pm888_remove,
	.id_table = pm888_id,
};
module_i2c_driver(pm888_i2c_driver);

MODULE_DESCRIPTION("Media Controller driver for pm888");
MODULE_AUTHOR("NVIDIA Corporation");
MODULE_LICENSE("GPL v2");
