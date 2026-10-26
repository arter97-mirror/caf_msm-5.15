// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries. */
/*
 * fspapp_icrypto_client.c - FSPApp QTEE Service Client Driver
 */
#define pr_fmt(fmt) "fspapp: %s: " fmt, __func__

#include <linux/version.h>
#include <linux/dma-buf.h>
#include <linux/firmware.h>
#include <linux/key.h>
#include <linux/key-type.h>
#include <keys/user-type.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/qtee_shmbridge.h>
#include <linux/firmware/qcom/si_object.h>
#include <linux/firmware/qcom/si_core_xts.h>
#include <linux/fscrypt.h>
#include <linux/ioctl.h>
#include <linux/cdev.h>
#include <linux/device.h>

/* ========================================================================= */
/* IFSPApp ICrypto definitions                                                        */
/* ========================================================================= */

//#Operation IDs

#define ICrypto_OP_cmac	0
#define ICrypto_OP_kdf	1
#define ICrypto_OP_device_kdf	2
#define ICrypto_OP_hkdf	3
#define ICrypto_OP_hwkey_cmac	4

//# CMAC Algorithm Identifiers

#define ICrypto_CMAC_ALGO_AES_128	1
#define ICrypto_CMAC_ALGO_AES_256	2
#define ICrypto_CMAC_ALGO_INVALID	99

//# HKDF Algorithm Identifiers

#define ICrypto_HKDF_ALGO_SHA1	1
#define ICrypto_HKDF_ALGO_SHA224	2
#define ICrypto_HKDF_ALGO_SHA256	3
#define ICrypto_HKDF_ALGO_SHA384	4
#define ICrypto_HKDF_ALGO_SHA512	5
#define ICrypto_HKDF_ALGO_MD5	6
#define ICrypto_HKDF_ALGO_SM3	7
#define ICrypto_HKDF_ALGO_INVALID	99

#define ICrypto_ERROR_NOT_SUPPORTED	10

#define ICRYPTO_SERVICE_UID	11

#define KDF_OUT_LEN	64

#define FSPAPP_FSCRYPT_KEY_IDENTIFIER_SIZE	16

#define FSPAPP_FSCRYPT_IOC_MAGIC	'F'

#define FSPAPP_FSCRYPT_ADD_KEY_FROM_ICRYPTO \
	_IOWR(FSPAPP_FSCRYPT_IOC_MAGIC, 1, \
		struct fspapp_fscrypt_add_key_arg)

struct fspapp_fscrypt_add_key_arg {
	__s32 mount_fd;
	__u8 identifier[FSPAPP_FSCRYPT_KEY_IDENTIFIER_SIZE];
	char mount_path[64];
};


struct fspapp_icrypto_dev {
	dev_t devt;
	struct cdev cdev;
	struct class *class;
	struct device *device;
};


static struct si_object *icrypto_service;
static struct si_object_invoke_ctx icrypto_oic;

static DEFINE_MUTEX(icrypto_lock);

#ifdef CONFIG_FSPAPP_CLIENT
extern struct key *dmcrypt_keyring;
#endif

static const struct file_operations fspapp_fscrypt_fops;

static struct fspapp_icrypto_dev icrypto_dev;

/**
 * add_key_to_keyring() - Add a derived ICrypto KDF key to the
 * dm-crypt private keyring
 * @key: Derived key buffer
 * @key_len: Length of derived key
 *
 * Adds a filesystem encryption key derived using the ICrypto KDF
 * service to the dm-crypt private keyring. The dm-crypt keyring
 * is created if it does not already exist.
 *
 * Return: 0 on success, negative errno on failure.
 */

static int add_key_to_keyring(const u8 *key, size_t key_len, const char *desc)
{
	key_ref_t key_ref;
	key_ref_t search_ref;
	int ret;


	if (!key || !key_len)
		return -EINVAL;

	if (!dmcrypt_keyring) {
		dmcrypt_keyring = keyring_alloc(
				"dmcrypt",
				GLOBAL_ROOT_UID,
				GLOBAL_ROOT_GID,
				current_cred(),
				KEY_POS_ALL,
				KEY_ALLOC_NOT_IN_QUOTA,
				NULL,
				NULL);

		if (IS_ERR(dmcrypt_keyring)) {
			ret = PTR_ERR(dmcrypt_keyring);
			dmcrypt_keyring = NULL;
			pr_err("keyring_alloc failed rc=%d\n", ret);
			return ret;
		}
	}

	search_ref = keyring_search(
			make_key_ref(dmcrypt_keyring, true),
			&key_type_logon,
			desc,
			false);

	if (!IS_ERR(search_ref)) {
		pr_info("ICrypto key already exists in keyring\n");
		key_ref_put(search_ref);
		return 0;
	}

	key_ref = key_create_or_update(
			make_key_ref(dmcrypt_keyring, true),
			"logon",
			desc,
			key,
			key_len,
			KEY_POS_ALL,
			KEY_ALLOC_IN_QUOTA);

	if (IS_ERR(key_ref)) {
		ret = PTR_ERR(key_ref);
		pr_err("ICrypto key create failed rc=%d\n", ret);
		return ret;
	}

	key_ref_put(key_ref);

	pr_info("ICrypto KDF key added to keyring successfully\n");

	return 0;
}

/* -================================ */
/*
 * ICrypto_kdf()
 *
 * si_arg[] layout (ObjectCounts_pack(3,1,0,0))
 *
 * args[0]: SI_AT_IB  key
 * args[1]: SI_AT_IBB label
 * args[2]: SI_AT_IBB context
 * args[3]: SI_AT_OB outputt
 * args[4\]: SI_AT_END
 */
static int icrypto_kdf(const void *key,
		size_t key_len,
		const void *label,
		size_t label_len,
		const void *context,
		size_t context_len,
		void *output,
		size_t output_len,
		size_t *output_lenout)
{
	int ret;
	int result;
	struct si_arg args[5] = {0};

	if (!icrypto_service)
		return -ENODEV;

	args[0].type = SI_AT_IB;
	args[0].b.addr = (void *)key;
	args[0].b.size = key_len;

	args[1].type = SI_AT_IB;
	args[1].b.addr = (void *)label;
	args[1].b.size = label_len;

	args[2].type = SI_AT_IB;
	args[2].b.addr = (void *)context;
	args[2].b.size = context_len;

	args[3].type = SI_AT_OB;
	args[3].b.addr = output;
	args[3].b.size = output_len;

	args[4].type = SI_AT_END;

	mutex_lock(&icrypto_lock);

	ret = si_object_do_invoke(&icrypto_oic,
			icrypto_service,
			ICrypto_OP_kdf,
			args,
			&result);

	mutex_unlock(&icrypto_lock);


	if (ret) {
		pr_err("transport error: %d\n", ret);
		return ret;
	}

	if (output_lenout)
		*output_lenout = args[3].b.size;

	return 0;
}

/**
 * open_icrypto_service() - Open connection to the ICrypto service
 *
 * Initializes the secure invocation context and establishes a
 * connection with the ICrypto trusted service. The returned
 * service handle is used by the KDF interface to derive
 * filesystem encryption keys.
 *
 * Return: 0 on success, negative errno on failure.
 */

static int open_icrypto_service(void)
{
	int ret;
	struct si_object *client_env = NULL_SI_OBJECT;


	ret = si_core_get_client_env(&icrypto_oic, &client_env);
	if (ret) {
		pr_err("si_core_get_client_env failed rc=%d\n", ret);
		return ret;
	}

	if (!client_env || client_env == NULL_SI_OBJECT) {
		pr_err("si_core_get_client_env returned invalid env\n");
		return ret;
	}

	ret = si_core_client_env_open(&icrypto_oic,
			client_env,
			ICRYPTO_SERVICE_UID,
			&icrypto_service);
	if (ret) {
		pr_err("si_core_client_env_open failed uid=0x%x rc=%d\n",
				ICRYPTO_SERVICE_UID, ret);
		icrypto_service = NULL;
		return ret;
	}

	return 0;
}

/**
 * close_icrypto_service() - Release the ICrypto service connection
 *
 * Releases the ICrypto service handle and cleans up the secure
 * invocation context associated with the driver.
 */

static void close_icrypto_service(void)
{

	mutex_lock(&icrypto_lock);

	if (icrypto_service) {
		put_si_object(icrypto_service);
		icrypto_service = NULL;
	}

	mutex_unlock(&icrypto_lock);
}


/**
 * get_kdf_key() - Derive filesystem encryption key using ICrypto KDF
 * @key_context: Context string used for key derivation
 * @kdf_out: Output buffer for derived key
 * @kdf_out_size: Size of output buffer
 * @kdf_out_len: Returned length of derived key
 *
 * Derives a filesystem-specific key using the ICrypto KDF service.
 * The context is used to generate unique keys for different
 * filesystems such as nvram, lcm, systemrw, and persist.
 *
 * Return: 0 on success, negative errno on failure.
 */

static int get_kdf_key(const char *key_context,
		       uint8_t *kdf_out,
		       size_t kdf_out_size,
		       size_t *kdf_out_len)
{
	int ret;

	static const char key_label[] = "RW_FS_Icrypto_FILESYSTEM_CEK";

	ret = icrypto_kdf((void *)NULL, 0,
			  (void *)key_label, strlen(key_label),
			  (void *)key_context, strlen(key_context),
			  (void *)kdf_out, kdf_out_size, kdf_out_len);
	if (ret) {
		pr_err("ICrypto_kdf failed: %d\n", ret);
		return ret;
	}

	return 0;
}


/**
 * fspapp_fscrypt_ioctl() - Handle fscrypt key provisioning requests
 * @file: Character device file handle
 * @cmd: IOCTL command identifier
 * @arg: Userspace argument buffer
 *
 * Receives fscrypt provisioning requests from secure-fscryptctl,
 * derives filesystem keys using the ICrypto KDF service, adds the
 * derived key to fscrypt, and returns the master key identifier
 * back to userspace.
 *
 * Return: 0 on success, negative errno on failure.
 */

static long fspapp_fscrypt_ioctl(struct file *file,
				 unsigned int cmd,
				 unsigned long arg)
{

	struct fspapp_fscrypt_add_key_arg *req = NULL;
	struct fd mount_fd;
	struct inode *inode;
	struct super_block *sb;

	const char *partition_name;
	char key_context[64];
	u8 raw_key[KDF_OUT_LEN] = {0};
	size_t raw_key_len = 0;

	int ret;


	if (cmd != FSPAPP_FSCRYPT_ADD_KEY_FROM_ICRYPTO) {
		pr_err("unsupported ioctl cmd=0x%x\n", cmd);
		return -ENOTTY;
	}


	req = memdup_user((const void __user *)arg, sizeof(*req));
	if (IS_ERR(req))
		return PTR_ERR(req);

	partition_name = strrchr(req->mount_path, '/');

	if (partition_name && *(partition_name + 1))
		partition_name++;
	else
		partition_name = req->mount_path;


	snprintf(key_context, sizeof(key_context), "ICRYPTO_%s", partition_name);

	mount_fd = fdget(req->mount_fd);
	if (!mount_fd.file) {
		pr_err("fdget failed for mount_fd=%d\n",
			req->mount_fd);
		ret = -EBADF;
		goto out_free_req;
	}


	inode = file_inode(mount_fd.file);
	if (!inode) {
		pr_err("failed to get inode from mount fd\n");
		ret = -EINVAL;
		goto out_fdput;
	}

	if (!S_ISDIR(inode->i_mode)) {
		pr_err("mount_fd not a directory inode mode=0%o\n",
		       inode->i_mode);
		ret = -ENOTDIR;
		goto out_fdput;
	}

	sb = inode->i_sb;
	if (!sb) {
		pr_err("superblock is NULL\n");
		ret = -EINVAL;
		goto out_fdput;
	}


	/* Open ICrypto service if not already opened */
	if (!icrypto_service) {
		ret = open_icrypto_service();
		if (ret) {
			pr_err("open_icrypto_service failed rc=%d\n",
			       ret);
			goto out_fdput;
		}
	}


	/* Derive key using ICrypto */
	ret = get_kdf_key(key_context,
			  raw_key,
			  sizeof(raw_key),
			  &raw_key_len);
	if (ret) {
		pr_err("get_kdf_key failed rc=%d\n",
		       ret);
		goto out_clear;
	}


	/* Add derived key to fscrypt */
	ret = fscrypt_add_key_from_kernel(sb,
					  raw_key,
					  raw_key_len,
					  req->identifier);
	if (ret) {
		pr_err("fscrypt_add_key_from_kernel failed rc=%d\n",
		       ret);
		goto out_clear;
	}

	/* Return identifier back to userspace */
	if (copy_to_user(
		    &((struct fspapp_fscrypt_add_key_arg __user *)arg)->identifier,
		    req->identifier,
		    FSPAPP_FSCRYPT_KEY_IDENTIFIER_SIZE)) {
		pr_err("copy_to_user failed for identifier\n");
		ret = -EFAULT;
		goto out_clear;
	}

out_clear:
	memzero_explicit(raw_key, sizeof(raw_key));

out_fdput:
	fdput(mount_fd);

out_free_req:
	kfree_sensitive(req);

	return ret;
}


/**
 * fspapp_fsIcrypto_chrdev_create() - allocate and register the character device
 * @fdev: per-device driver state
 *
 * Return: 0 on success, negative errno on failure
 */

static int fspapp_icrypto_chrdev_create(struct fspapp_icrypto_dev *fdev)
{
	int ret;

	ret = alloc_chrdev_region(&fdev->devt,
				  0,
				  1,
				  "fspapp_fscrypt");
	if (ret)
		return ret;

	cdev_init(&fdev->cdev,
		  &fspapp_fscrypt_fops);

	fdev->cdev.owner = THIS_MODULE;

	ret = cdev_add(&fdev->cdev,
		       fdev->devt,
		       1);
	if (ret)
		goto err_unregister;

	fdev->class = class_create(THIS_MODULE,
				   "fspapp_fscrypt");
	if (IS_ERR(fdev->class)) {
		ret = PTR_ERR(fdev->class);
		goto err_cdev;
	}

	fdev->device = device_create(fdev->class,
				     NULL,
				     fdev->devt,
				     NULL,
				     "fspapp_fscrypt");
	if (IS_ERR(fdev->device)) {
		ret = PTR_ERR(fdev->device);
		goto err_class;
	}

	pr_info("fspapp_icrypto: /dev/fspapp_fscrypt created\n");

	return 0;

err_class:
	class_destroy(fdev->class);

err_cdev:
	cdev_del(&fdev->cdev);

err_unregister:
	unregister_chrdev_region(fdev->devt, 1);

	return ret;
}

/**
 * fspapp_fsIcrypto_chrdev_destroy() - tear down the character device
 * @fdev: per-device driver state
 */

static void fspapp_icrypto_chrdev_destroy(struct fspapp_icrypto_dev *fdev)
{
	if (fdev->device)
		device_destroy(fdev->class,
			       fdev->devt);

	if (fdev->class)
		class_destroy(fdev->class);

	cdev_del(&fdev->cdev);

	unregister_chrdev_region(fdev->devt, 1);
}


/**
 * fspapp_icrypto_probe() - Initialize the ICrypto platform driver
 * @pdev: Platform device instance
 *
 * Opens the ICrypto service, derives filesystem encryption keys
 * using the ICrypto KDF API, adds the derived keys to the dm-crypt
 * private keyring, verifies key installation, and registers the
 * /dev/fspapp_fscrypt character device for userspace fscrypt
 * provisioning requests.
 *
 * Return: 0 on success, negative errno on failure.
 */

static int fspapp_icrypto_probe(struct platform_device *pdev)
{
	int ret;
	int i;
	uint8_t kdf_out[KDF_OUT_LEN] = {0};
	size_t kdf_out_len;
	char key_context[64];
	char key_desc[64];

	static const char * const fs_names[] = {
		"nvram",
		"lcm",
		"systemrw",
		"persist",
		"userdata",
		"cache"
	};


	ret = open_icrypto_service();
	if (ret) {
		pr_err("open_icrypto_service failed: %d\n", ret);
		return ret;
	}



	for (i = 0; i < ARRAY_SIZE(fs_names); i++) {


		memset(key_context, 0, sizeof(key_context));
		memset(key_desc, 0, sizeof(key_desc));
		memset(kdf_out, 0, sizeof(kdf_out));

		snprintf(key_context,
			sizeof(key_context),
			"ICRYPTO_%s",
			fs_names[i]);


		ret = get_kdf_key(key_context,
				kdf_out,
				sizeof(kdf_out),
				&kdf_out_len);
		if (ret) {
			pr_err("get_kdf_key failed for %s rc=%d\n",
					fs_names[i], ret);
			continue;
		}
		snprintf(key_desc,
			sizeof(key_desc),
			"crypt:icrypto_%s_key",
			fs_names[i]);
		ret = add_key_to_keyring(kdf_out,
					kdf_out_len,
					key_desc);
		if (ret) {
			pr_err("add_key_to_keyring failed for %s rc=%d\n",
			fs_names[i], ret);
		}
	}


	ret = fspapp_icrypto_chrdev_create(&icrypto_dev);
	if (ret) {
		pr_err("fspapp_icrypto_chrdev_create failed rc=%d\n",
	       ret);
		return ret;
	}


	return 0;
}

static int fspapp_icrypto_remove(struct platform_device *pdev)
{
	close_icrypto_service();
	pr_info("KDF test module unloaded\n");

	fspapp_icrypto_chrdev_destroy(&icrypto_dev);

	return 0;
}


static int fspapp_fscrypt_open(struct inode *inode, struct file *file)
{

	return 0;
}

static const struct file_operations fspapp_fscrypt_fops = {
	.owner          = THIS_MODULE,
	.open           = fspapp_fscrypt_open,
	.unlocked_ioctl = fspapp_fscrypt_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = fspapp_fscrypt_ioctl,
#endif
};

static const struct of_device_id fspapp_icrypto_match[] = {
	{ .compatible = "qcom,fspapp-icrypto" },
	{ }
};

static struct platform_driver fspapp_icrypto_driver = {
	.probe = fspapp_icrypto_probe,
	.remove = fspapp_icrypto_remove,
	.driver = {
		.name = "fspapp_icrypto",
		.of_match_table = fspapp_icrypto_match,
	},
};

module_platform_driver(fspapp_icrypto_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Fspapp ICrypto KDF");
