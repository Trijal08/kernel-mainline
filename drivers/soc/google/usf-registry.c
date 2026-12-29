// SPDX-License-Identifier: GPL-2.0
/*
 * Kernel-side loader for the AoC USF sensor registry.
 *
 * The USF servers come up dormant: the firmware probes no physical sensor
 * until it has been handed a registry describing what is on the board.  That
 * registry is a set of `.reg` scripts -- node/property text carrying ?+CDT
 * stage directives -- which are uploaded one per RegistryLoadScript, each
 * stamped with the device CDT, and followed by a single write of /.loaded = 1
 * that fires the AoC's one-shot startup.
 *
 * The vendor stack does this from a userspace HAL, and the mainline port it
 * was reverse-engineered from uses a userspace daemon, because on Android the
 * scripts are split between a read-only vendor partition and a read-write
 * persist partition holding per-unit calibration.  Here they come through
 * request_firmware() instead: the kernel owns the whole path, so the sensors
 * work from an initramfs with no daemon and no ordering against userspace.
 *
 * The AoC evaluates the ?+/?- directives itself against the CDT we stamp in,
 * so nothing here parses the scripts -- each file goes up verbatim, in the
 * order the device tree lists it, which is the order the HAL uploads them in.
 *
 * The one thing this cannot do is calibration write-back.  Online calibration
 * on the vendor stack writes refined values back to persist, and the kernel
 * has no business writing to a partition; sensors probe and report, and cal
 * refinement does not happen.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#define pr_fmt(fmt) "usf-registry: " fmt

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>

#include <linux/soc/google/aoc.h>
#include <linux/soc/google/usf.h>

/*
 * A script is NUL-terminated on the wire and the terminator is counted.  Most
 * firmware files already end in one; append it when they do not rather than
 * trusting the packaging.
 *
 * Return: 1, 0 if an @optional file cannot be read, or a negative errno.
 */
static int usf_upload_script(struct usf_session *s, struct device *dev,
			     const char *name, u32 cdt, bool optional)
{
	const struct firmware *fw;
	const u8 *script;
	u8 *tmp = NULL;
	size_t len;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret) {
		dev_err(dev, "registry script %s not found: %d\n", name, ret);
		return optional ? 0 : ret;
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

	return ret ?: 1;
}

/*
 * The CDT identifies the board and its stepping, and the AoC evaluates every
 * script's ?+CDT/?-CDT stage directives against it, so getting it right decides
 * which sensors are described at all.
 *
 * It is not a property: the bootloader leaves /chosen/plat as a node of
 * separate fields, which compose into 0xPPPPSJIV -- product in the top 16 bits,
 * then stage, major, minor and variant a nibble each.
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

	/* An override wins, for a board whose bootloader leaves no plat node. */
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
 * Which scripts to upload, and in what order.  Either the device tree names
 * them directly, or -- when the set is not known until the vendor files are
 * staged -- a manifest in the firmware path lists them one per line, blank
 * lines and #-comments ignored.  Order is significant either way: it is the
 * order the vendor HAL uploads in, and the AoC applies them in sequence.
 */
#define USF_MANIFEST_DEFAULT	"google/usf/registry.manifest"

static int usf_load_from_manifest(struct usf_session *s, struct device *dev,
				  struct device_node *np, u32 cdt)
{
	const struct firmware *fw;
	const char *manifest;
	char *text, *line, *cur;
	int n = 0, ret;

	if (of_property_read_string(np, "google,usf-registry-manifest",
				    &manifest))
		manifest = USF_MANIFEST_DEFAULT;

	ret = request_firmware(&fw, manifest, dev);
	if (ret) {
		dev_err(dev, "no registry list: neither google,usf-registry nor %s (%d)\n",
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

		ret = usf_upload_script(s, dev, line, cdt, false);
		if (ret < 0)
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

/*
 * The values for the light and proximity sensors depend on the panel above them.
 * The scripts have those of all panels, by names that only the vendor uses.
 */
static const struct of_device_id usf_panel_names[] = {
	{ .compatible = "google,bigsurf", .data = "panel-b" },
	{ .compatible = "google,shoreline", .data = "panel-a" },
	{ }
};

static void usf_registry_set_panel(struct usf_session *s, struct device *dev)
{
	const struct of_device_id *match;
	struct device_node *np;
	int ret;

	/* The caller follows this panel, so the DSI host has corrected it */
	np = of_parse_phandle(dev->of_node, "panel", 0);
	if (!np)
		return;
	match = of_match_node(usf_panel_names, np);
	of_node_put(np);
	if (!match)
		return;

	ret = usf_session_registry_set(s, "/dev/display_info/0", "panel_name",
				       match->data);
	if (ret)
		dev_warn(dev, "cannot name the panel to the sensors: %d\n",
			 ret);
	else
		dev_dbg(dev, "the sensors are below %s\n",
			(const char *)match->data);
}

/*
 * The registry is AoC-global state, not per-session: the IIO bridge and the
 * wake-gesture driver each hold their own session but talk to one AoC, and
 * /.loaded fires a one-shot startup.  Whichever probes first loads it; the
 * other finds it done.  The AoC forgets it when it starts again.
 */
static DEFINE_MUTEX(usf_registry_lock);
static unsigned int usf_registry_boot;

static int usf_registry_load_locked(struct usf_session *s)
{
	struct device *dev = usf_session_dev(s);
	struct device_node *np;
	int count, ncal, i, ret;
	u32 cdt;

	/*
	 * The scripts are described on the AoC node, not on the consumer's:
	 * the registry is one piece of AoC-global state, and both the IIO
	 * bridge and the wake-gesture driver ask for it.
	 */
	np = usf_session_aoc_dev(s)->of_node;

	ret = usf_session_registry_open(s);
	if (ret) {
		dev_err(dev, "Registry server not reachable: %d\n", ret);
		return ret;
	}

	cdt = usf_registry_cdt(dev, np);

	usf_registry_set_panel(s, dev);

	count = of_property_count_strings(np, "google,usf-registry");
	if (count <= 0) {
		count = usf_load_from_manifest(s, dev, np, cdt);
		if (count < 0)
			return count;
	} else {
		for (i = 0; i < count; i++) {
			const char *name;

			ret = of_property_read_string_index(np,
							    "google,usf-registry",
							    i, &name);
			if (ret)
				return ret;

			ret = usf_upload_script(s, dev, name, cdt, false);
			if (ret < 0)
				return ret;
		}
	}

	/*
	 * What the factory measured on this very device. The sensors work without
	 * it, so do not let a device with a missing or broken file go without all
	 * of them.
	 */
	ncal = of_property_count_strings(np, "google,usf-calibration");
	for (i = 0; i < ncal; i++) {
		const char *name;

		ret = of_property_read_string_index(np, "google,usf-calibration",
						    i, &name);
		if (ret)
			return ret;

		ret = usf_upload_script(s, dev, name, cdt, true);
		if (ret < 0)
			return ret;
		count += ret;
	}

	/*
	 * Only now: the AoC starts USF on the falling edge of this write, and
	 * anything not yet uploaded would be missed by that one-shot.
	 */
	ret = usf_session_registry_set(s, "/", "loaded", "1");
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
	unsigned int boot = aoc_boot_count(usf_session_aoc_dev(s));
	int ret;

	mutex_lock(&usf_registry_lock);
	if (usf_registry_boot == boot) {
		mutex_unlock(&usf_registry_lock);
		return 0;
	}

	ret = usf_registry_load_locked(s);
	if (!ret)
		usf_registry_boot = boot;
	mutex_unlock(&usf_registry_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(usf_registry_load);
