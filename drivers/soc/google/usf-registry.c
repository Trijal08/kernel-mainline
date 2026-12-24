// SPDX-License-Identifier: GPL-2.0
/*
 * Registry of the sensors of the Google AOC
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The firmware does not start the sensors until it has scripts that describe
 * them. It evaluates the conditions in them itself.
 */

#define pr_fmt(fmt) "usf-registry: " fmt

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>

#include <linux/soc/google/usf.h>

/* A script has to end with a NUL, which not all files have */
static int usf_upload_script(struct usf_session *s, struct device *dev,
			     const char *name, u32 cdt)
{
	const struct firmware *fw;
	const u8 *script;
	u8 *tmp = NULL;
	size_t len;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret) {
		dev_err(dev, "registry script %s not found: %d\n", name, ret);
		return ret;
	}

	if (fw->size && fw->data[fw->size - 1] == '\0') {
		script = fw->data;
		len = fw->size;
	} else {
		tmp = kmalloc(fw->size + 1, GFP_KERNEL);
		if (!tmp) {
			release_firmware(fw);
			return -ENOMEM;
		}
		memcpy(tmp, fw->data, fw->size);
		tmp[fw->size] = '\0';
		script = tmp;
		len = fw->size + 1;
	}

	ret = usf_session_load_script(s, script, len, cdt);
	if (ret)
		dev_err(dev, "LoadScript(%s, %zu bytes) failed: %d\n", name,
			len, ret);
	else
		dev_dbg(dev, "LoadScript(%s, %zu bytes) ok\n", name, len);

	kfree(tmp);
	release_firmware(fw);

	return ret;
}

/*
 * The scripts depend on the board and its revision. The id has the product in
 * the upper 16 bits, and four bits each for stage, major, minor and variant.
 */
static u32 usf_compose_cdt(u32 product, u32 stage, u32 major, u32 minor,
			   u32 variant)
{
	return ((product & 0xffff) << 16) | ((stage & 0xf) << 12) |
	       ((major & 0xf) << 8) | ((minor & 0xf) << 4) | (variant & 0xf);
}

static u32 usf_registry_cdt(struct device *dev, struct device_node *np)
{
	u32 product, stage, major, minor, variant;
	struct device_node *plat;
	u32 cdt = 0;

	/*
	 * An override wins, for a board whose bootloader leaves no plat node.
	 */
	if (!of_property_read_u32(np, "google,usf-cdt", &cdt))
		return cdt;

	plat = of_find_node_by_path("/chosen/plat");
	if (!plat) {
		dev_warn(dev,
			 "no /chosen/plat; scripts gated on ?+CDT will not apply\n");
		return 0;
	}

	if (of_property_read_u32(plat, "product", &product) ||
	    of_property_read_u32(plat, "stage", &stage) ||
	    of_property_read_u32(plat, "major", &major) ||
	    of_property_read_u32(plat, "minor", &minor) ||
	    of_property_read_u32(plat, "variant", &variant)) {
		dev_warn(dev,
			 "/chosen/plat is incomplete; scripts gated on ?+CDT will not apply\n");
		of_node_put(plat);
		return 0;
	}
	of_node_put(plat);

	cdt = usf_compose_cdt(product, stage, major, minor, variant);
	dev_dbg(dev, "CDT 0x%08x (product %u stage %u %u.%u variant %u)\n",
		cdt, product, stage, major, minor, variant);

	return cdt;
}

/*
 * The scripts are in the device tree or in a manifest with one file in each
 * line. Their order matters.
 */
#define USF_MANIFEST_DEFAULT	"google/usf/registry.manifest"

static int usf_load_from_manifest(struct usf_session *s, struct device *dev,
				  struct device_node *np, u32 cdt)
{
	const struct firmware *fw;
	char *text, *line, *cur;
	const char *manifest;
	int n = 0, ret;

	if (of_property_read_string(np, "google,usf-registry-manifest",
				    &manifest))
		manifest = USF_MANIFEST_DEFAULT;

	ret = request_firmware(&fw, manifest, dev);
	if (ret) {
		dev_err(dev,
			"no registry list: neither google,usf-registry nor %s (%d)\n",
			manifest, ret);
		return ret;
	}

	text = kmemdup_nul(fw->data, fw->size, GFP_KERNEL);
	release_firmware(fw);
	if (!text)
		return -ENOMEM;

	cur = text;
	while ((line = strsep(&cur, "\n"))) {
		line = strim(line);
		if (!*line || *line == '#')
			continue;

		ret = usf_upload_script(s, dev, line, cdt);
		if (ret)
			goto out;
		n++;
	}

	if (!n) {
		dev_err(dev, "%s lists no scripts\n", manifest);
		ret = -EINVAL;
		goto out;
	}

	ret = n;
out:
	kfree(text);

	return ret;
}

/* There is one registry for all sessions, so only the first one loads it */
static DEFINE_MUTEX(usf_registry_lock);
static bool usf_registry_done;

static int usf_registry_load_locked(struct usf_session *s)
{
	struct device *dev = usf_session_dev(s);
	struct device_node *np;
	int count, i, ret;
	u32 cdt;

	/*
	 * The scripts are in the node of the AOC because all sensors share them
	 */
	np = usf_session_aoc_dev(s)->of_node;

	ret = usf_session_registry_open(s);
	if (ret) {
		dev_err(dev, "Registry server not reachable: %d\n", ret);
		return ret;
	}

	cdt = usf_registry_cdt(dev, np);

	count = of_property_count_strings(np, "google,usf-registry");
	if (count <= 0) {
		count = usf_load_from_manifest(s, dev, np, cdt);
		if (count < 0)
			return count;
		goto loaded;
	}

	for (i = 0; i < count; i++) {
		const char *name;

		ret = of_property_read_string_index(np, "google,usf-registry",
						    i, &name);
		if (ret)
			return ret;

		ret = usf_upload_script(s, dev, name, cdt);
		if (ret)
			return ret;
	}

loaded:

	/* This starts the sensors, so all scripts have to be loaded before */
	ret = usf_session_set_loaded(s);
	if (ret) {
		dev_err(dev, "setting /.loaded failed: %d\n", ret);
		return ret;
	}

	dev_info(dev, "sensor registry loaded (%d scripts, CDT 0x%08x)\n",
		 count, cdt);

	return 0;
}

int usf_registry_load(struct usf_session *s)
{
	int ret;

	mutex_lock(&usf_registry_lock);
	if (usf_registry_done) {
		mutex_unlock(&usf_registry_lock);
		return 0;
	}

	ret = usf_registry_load_locked(s);
	if (!ret)
		usf_registry_done = true;
	mutex_unlock(&usf_registry_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(usf_registry_load);
