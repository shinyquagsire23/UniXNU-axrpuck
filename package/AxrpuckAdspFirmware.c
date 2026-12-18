// SPDX-License-Identifier: BSD-2-Clause-Patent
// The audio DSP's images as files: /private/var/ngpu/fw/adsp.mbn and adsp_dtb.mbn. The GPU add-on carries them
// (build-axrpuck-gpu-userspace.py adds them after their length and SHA-256 matched scripts/data/niobe-adsp-firmware.json). The kernel
// unpacks the add-on below /private/var/ngpu before launchd starts. They are too large for the kernel's own segments (18 MiB). Each
// file is read whole into one kernel buffer through the VFS (the vn_rdwr loop of UniXNU-sheng's AdspFirmware.c). The caller frees the
// buffer once the image is authenticated. Plain reads on the DSP thread, which does no interrupt work.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <IOKit/IOLib.h>

int axrpuck_fw_load(const char *path, uint8_t **bytes, uint64_t *size);
void axrpuck_fw_free(uint8_t *bytes, uint64_t size);

int axrpuck_fw_load(const char *path, uint8_t **bytes, uint64_t *size)
{
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = NULLVP;
    struct vnode_attr va;
    *bytes = NULL;
    *size = 0;
    int error = vnode_open(path, FREAD, 0, 0, &vp, ctx);
    if (error) return error;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    if ((error = vnode_getattr(vp, &va, ctx)) || !VATTR_IS_SUPPORTED(&va, va_data_size) || !va.va_data_size ||
        va.va_data_size > 64ull << 20) {
        vnode_close(vp, FREAD, ctx);
        return error ? error : EFTYPE;
    }
    const uint64_t file_bytes = va.va_data_size;
    uint8_t *out = IOMallocData((vm_size_t)file_bytes);
    if (!out) {vnode_close(vp, FREAD, ctx); return ENOMEM;}
    uint64_t done = 0;
    while (!error && done < file_bytes) {
        const int want = file_bytes - done > (1u << 30) ? (1 << 30) : (int)(file_bytes - done);
        int resid = want;
        error = vn_rdwr(UIO_READ, vp, (caddr_t)(out + done), want, (off_t)done, UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx),
                        &resid, vfs_context_proc(ctx));
        if (!error && resid == want) error = EIO;  // end of file before the bytes asked for
        done += (uint64_t)(want - resid);
    }
    vnode_close(vp, FREAD, ctx);
    if (error) {IOFreeData(out, (vm_size_t)file_bytes); return error;}
    *bytes = out;
    *size = file_bytes;
    return 0;
}

void axrpuck_fw_free(uint8_t *bytes, uint64_t size)
{
    if (bytes) IOFreeData(bytes, (vm_size_t)size);
}
