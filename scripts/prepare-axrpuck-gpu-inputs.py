#!/usr/bin/env python3
"""Generate package/AxrpuckGpuInputs.h, the Adreno830Board inputs of the puck's Adreno 831 (niobe, KGSL gen8_4_0).

Modelled on UniXNU-Pagani_SM8750 scripts/prepare-pagani-gpu-inputs.py (BSD-2-Clause-Patent), with one source: the live
device tree Android booted with (captures/platform/niobe_live.dtb, read from /sys/firmware/fdt). The puck's UniXNU DTS does
not describe the GPU, so every window, interrupt, stream, table and bin below is read from that capture. The few inputs no DT
carries are constants of this file, each with its source:

  CHIP_ID      0x44050100  Vulkan deviceID of the Adreno 831 under Android (KGSL gen8_4_0)
  SOC_ID       629         /sys/devices/soc0/soc_id (NIOBE); equals qcom,msm-id, which is checked
  SMMU_ACTLR   0x303       the subset of the DT value (0x32b) that stuck under the 13T's hypervisor; re-measure here
  SPEEDBIN_*   from the gpu_speed_bin cell, including its first bit (bits <2 9>), which the 13T's cell did not have

Left out on purpose (zero windows, the driver leaves the feature off): TSENS (Sm8750Tsens reads sensors 1..8 of one
controller, niobe's GPU zones are sensors 5..12 of tsens1) and LLCC (llcc-v50: one base plus one broadcast window, not the
SM8750 layout).

The output is generated; --check regenerates and compares.
"""
import argparse
import struct
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WORKSPACE = DEVICE.parents[1]
OUTPUT = DEVICE / 'package/AxrpuckGpuInputs.h'
LIVE = WORKSPACE / 'captures/platform/niobe_live.dtb'
CHIP_ID, SOC_ID, SMMU_ACTLR = 0x44050100, 629, 0x303
MAX_LEVELS, MAX_SKUS, BINS = 16, 4, 6        # Adreno830LevelMax, Adreno830BinSkus, Adreno830BinCount


def fail(message):
    raise SystemExit('prepare-axrpuck-gpu-inputs: ' + message)


class Node:
    def __init__(self, name, parent):
        self.name, self.parent, self.props, self.children = name, parent, {}, {}

    def path(self):
        return '/' if self.parent is None else self.parent.path().rstrip('/') + '/' + self.name

    def u32s(self, key):
        raw = self.props.get(key)
        if raw is None:
            fail(f'{self.path()}: no {key}')
        return list(struct.unpack(f'>{len(raw) // 4}I', raw))

    def u32(self, key, default=None):
        if key not in self.props:
            if default is None:
                fail(f'{self.path()}: no {key}')
            return default
        values = self.u32s(key)
        if len(values) != 1:
            fail(f'{self.path()}: {key} is not one cell')
        return values[0]

    def strings(self, key):
        raw = self.props.get(key, b'')
        return [s.decode() for s in raw.split(b'\0')[:-1]]

    def cells(self, key, default):
        return struct.unpack('>I', self.props[key])[0] if key in self.props else default

    def reg(self):
        parent = self.parent
        ac, sc = parent.cells('#address-cells', 2), parent.cells('#size-cells', 1)
        values, result = self.u32s('reg'), []
        for i in range(0, len(values), ac + sc):
            address = sum(v << (32 * (ac - 1 - k)) for k, v in enumerate(values[i:i + ac]))
            size = sum(v << (32 * (sc - 1 - k)) for k, v in enumerate(values[i + ac:i + ac + sc]))
            result.append((address, size))
        return result

    def named_reg(self, name):
        names = self.strings('reg-names')
        if name not in names:
            fail(f'{self.path()}: no reg named {name}')
        return self.reg()[names.index(name)]

    def interrupts(self):
        """GIC <type number flags> triplets as (INTID, flags); SPI only."""
        values = self.u32s('interrupts')
        if len(values) % 3:
            fail(f'{self.path()}: interrupts are not GIC triplets')
        result = []
        for i in range(0, len(values), 3):
            if values[i] != 0:
                fail(f'{self.path()}: interrupt {i // 3} is not an SPI')
            result.append((values[i + 1] + 32, values[i + 2]))
        return result

    def named_interrupt(self, name):
        names = self.strings('interrupt-names')
        if name not in names:
            fail(f'{self.path()}: no interrupt named {name}')
        return self.interrupts()[names.index(name)][0]

    def walk(self):
        yield self
        for child in self.children.values():
            yield from child.walk()


def read_fdt(data):
    magic, _, off_struct, off_strings = struct.unpack_from('>4I', data, 0)
    if magic != 0xd00dfeed:
        fail('not a flattened device tree')
    root, node, offset = None, None, off_struct
    while True:
        token = struct.unpack_from('>I', data, offset)[0]
        offset += 4
        if token == 1:
            end = data.index(b'\0', offset)
            name = data[offset:end].decode()
            offset = (end + 4) & ~3
            child = Node(name, node)
            if node is None:
                root = child
            else:
                node.children[name] = child
            node = child
        elif token == 2:
            node = node.parent
        elif token == 3:
            length, name_offset = struct.unpack_from('>2I', data, offset)
            offset += 8
            key = data[off_strings + name_offset:data.index(b'\0', off_strings + name_offset)].decode()
            node.props[key] = data[offset:offset + length]
            offset = (offset + length + 3) & ~3
        elif token == 4:
            continue
        elif token == 9:
            return root
        else:
            fail(f'bad FDT token {token:#x}')


def find(root, path):
    node = root
    for part in path.strip('/').split('/'):
        if part not in node.children:
            fail(f'{path}: not in the device tree')
        node = node.children[part]
    return node


def by_phandle(root, handle):
    for node in root.walk():
        if 'phandle' in node.props and node.u32('phandle') == handle:
            return node
    fail(f'no node with phandle {handle:#x}')


def stream(node, smmu_handle):
    specifier = node.u32s('iommus')
    if len(specifier) != 3 or specifier[0] != smmu_handle or specifier[2] != 0:
        fail(f'{node.path()}: iommus is not one <&kgsl_smmu SID 0>')
    return specifier[1]


LEVEL_PROPS = {'reg', 'qcom,gpu-freq', 'qcom,level', 'qcom,bus-min', 'qcom,bus-freq', 'qcom,bus-max', 'qcom,acd-level',
               'qcom,cx-level', 'name'}
BIN_PROPS = {'qcom,speed-bin', 'qcom,sku-codes', 'qcom,initial-pwrlevel', '#address-cells', '#size-cells', 'name'}


def level_bins(gpu, ddr_levels):
    """qcom,gpu-pwrlevel-bins in DT order; each table ascending, the initial level kept as the DT index (0 = fastest)."""
    result = []
    for node in gpu.children['qcom,gpu-pwrlevel-bins'].children.values():
        if not node.name.startswith('qcom,gpu-pwrlevels-'):
            continue
        extra = set(node.props) - BIN_PROPS
        if extra:
            fail(f'{node.path()}: unhandled properties {sorted(extra)}')
        levels = {}
        for level in node.children.values():
            extra = set(level.props) - LEVEL_PROPS
            if extra:
                fail(f'{level.path()}: unhandled properties {sorted(extra)}')
            freq = level.u32('qcom,gpu-freq')
            if freq == 0:
                continue
            if freq % 1000:
                fail(f'{level.path()}: frequency is not a whole kHz')
            bus = level.u32('qcom,bus-freq')
            entry = {'khz': freq // 1000, 'vlvl': level.u32('qcom,level'), 'bus_min': level.u32('qcom,bus-min', bus),
                     'bus': bus, 'bus_max': level.u32('qcom,bus-max', bus), 'acd': level.u32('qcom,acd-level', 0)}
            if not entry['bus_min'] <= entry['bus'] <= entry['bus_max'] < ddr_levels:
                fail(f'{level.path()}: bus votes out of order or past qcom,bus-table-ddr')
            levels[level.u32('reg')] = entry
        count = len(levels)
        if sorted(levels) != list(range(count)) or not 0 < count <= MAX_LEVELS:
            fail(f'{node.path()}: level indices are not 0..{count - 1} or more than {MAX_LEVELS}')
        ordered = [levels[i] for i in range(count)]
        if any(b['khz'] >= a['khz'] for a, b in zip(ordered, ordered[1:])):
            fail(f'{node.path()}: levels are not in descending frequency order')
        skus = node.u32s('qcom,sku-codes') if 'qcom,sku-codes' in node.props else []
        initial = node.u32('qcom,initial-pwrlevel')
        speed = node.u32('qcom,speed-bin') if 'qcom,speed-bin' in node.props else None
        if len(skus) > MAX_SKUS or initial >= count or (speed is None and not skus):
            fail(f'{node.path()}: bad SKU codes, initial level or speed bin')
        result.append({'name': node.name, 'speed_bin': speed or 0, 'skus': skus, 'initial': initial,
                       'levels': list(reversed(ordered))})
    if not 0 < len(result) <= BINS:
        fail(f'{len(result)} power-level bins, the driver takes 1..{BINS}')
    return result


def common_levels(bins):
    """The ascending prefix every bin agrees on in kHz, vlvl and ACD; bus votes the lowest any bin gives."""
    common = []
    for i in range(min(len(b['levels']) for b in bins)):
        first = bins[0]['levels'][i]
        if any((b['levels'][i]['khz'], b['levels'][i]['vlvl'], b['levels'][i]['acd']) !=
               (first['khz'], first['vlvl'], first['acd']) for b in bins):
            break
        common.append({k: (min(b['levels'][i][k] for b in bins) if k.startswith('bus') else first[k]) for k in first})
    return common


def values(live):
    gpu, gmu = find(live, '/soc/qcom,kgsl-3d0@3d00000'), find(live, '/soc/qcom,gmu@3d37000')
    smmu, iommu = find(live, '/soc/kgsl-smmu@3da0000'), find(live, '/soc/qcom,kgsl-iommu@3da0000')
    out = {}

    def put(name, value, note):
        out[name] = (value, note)

    if 'qcom,adreno-gpu-gen8-4-0' not in gpu.strings('compatible'):
        fail('the GPU is not qcom,adreno-gpu-gen8-4-0')
    for key, name in (('GPU', 'kgsl_3d0_reg_memory'), ('RSCC', 'rscc'), ('CX_DBGC', 'cx_dbgc'), ('CX_MISC', 'cx_misc')):
        put(f'WINDOW_{key}', gpu.named_reg(name), f'kgsl-3d0 reg {name}')
    for key, name in (('GMU', 'gmu'), ('GMU_AO', 'gmu_ao_blk_dec0')):
        put(f'WINDOW_{key}', gmu.named_reg(name), f'gmu reg {name}')
    put('WINDOW_GPUCC', find(live, '/soc/clock-controller@3d90000').reg()[0], 'gpucc reg')
    put('WINDOW_GCC', find(live, '/soc/clock-controller@100000').reg()[0], 'gcc reg')
    put('WINDOW_SMMU', smmu.reg()[0], 'kgsl-smmu reg base')
    put('WINDOW_CMD_DB', find(live, '/reserved-memory/aop_cmd_db_region@81c60000').reg()[0], 'aop_cmd_db_region reg')
    put('WINDOW_SMEM', find(live, '/reserved-memory/smem_region@81d00000').reg()[0], 'smem_region reg')
    zap = by_phandle(live, gpu.children['zap-shader'].u32('memory-region'))
    if 'no-map' not in zap.props:
        fail(f'{zap.path()} is not no-map')
    put('WINDOW_ZAP', zap.reg()[0], f'{zap.path()} reg (zap-shader memory-region), no-map')
    names, cells = gpu.strings('nvmem-cell-names'), gpu.u32s('nvmem-cells')
    if names != ['speed_bin'] or len(cells) != 1:
        fail('kgsl-3d0: nvmem-cells is not the speed_bin cell')
    fuse = by_phandle(live, cells[0])
    qfprom = fuse.parent
    put('WINDOW_QFPROM', qfprom.reg()[0], f'{qfprom.path()} reg')
    rsc = find(live, '/soc/rsc@17a00000')
    if rsc.children['drv@2'].u32('qcom,drv-id') != 2 or rsc.children['drv@2'].u32('qcom,tcs-offset') != 0xd00:
        fail('apps_rsc drv@2 is not DRV 2 with its TCSes at 0xd00')
    put('WINDOW_RSC_DRV2', rsc.named_reg('drv-2'), 'apps_rsc reg drv-2 (TCS offset 0xd00)')
    put('WINDOW_AOSS_MSGRAM', find(live, '/soc/power-controller@c320000').reg()[0], 'aoss_qmp reg')
    put('WINDOW_IPCC', find(live, '/soc/qcom,ipcc@404000').reg()[0], 'ipcc reg')
    put('CHIP_ID', CHIP_ID, 'Adreno 831 (gen8_4_0), measured: Vulkan deviceID under Android')
    msm = live.u32s('qcom,msm-id')
    if SOC_ID not in {v & 0xffff for v in msm[0::2]}:
        fail(f'SoC id {SOC_ID} is not in qcom,msm-id')
    put('SOC_ID', SOC_ID, 'SMEM socinfo id (soc0/soc_id NIOBE), in qcom,msm-id')
    for key, name in (('GPU', 'kgsl_3d0_irq'), ('CX_HOST', 'cx_host_irq')):
        put(f'IRQ_{key}', gpu.named_interrupt(name), f'kgsl-3d0 interrupt {name} (INTID)')
    for key, name in (('HFI', 'hfi'), ('GMU', 'gmu')):
        put(f'IRQ_{key}', gmu.named_interrupt(name), f'gmu interrupt {name} (INTID)')
    if smmu.u32('#global-interrupts') != 1 or smmu.u32('#iommu-cells') != 2:
        fail('kgsl-smmu: expected one global interrupt and #iommu-cells = 2')
    irqs = [intid for intid, _ in smmu.interrupts()]
    if len(irqs) < 5:
        fail('kgsl-smmu: fewer than four context-bank interrupts')
    put('IRQ_SMMU_GLOBAL', irqs[0], 'kgsl-smmu global interrupt (INTID)')
    put('IRQ_SMMU_CB', irqs[1:5], 'kgsl-smmu context banks 0..3 (INTID)')
    put('IRQ_SCM_WAITQ', find(live, '/firmware/qcom_scm').interrupts()[0][0], 'qcom_scm wait-queue interrupt (INTID)')
    handle = smmu.u32('phandle')
    put('SID_GPU', stream(iommu.children['gfx3d_user'], handle), 'kgsl-iommu gfx3d_user')
    put('SID_LPAC', stream(iommu.children['gfx3d_lpac'], handle), 'kgsl-iommu gfx3d_lpac')
    put('SID_GMU', stream(gmu, handle), 'gmu iommus')
    actlr = smmu.u32s('qcom,actlr')
    if len(actlr) != 3:
        fail('kgsl-smmu qcom,actlr is not one <SID MASK VALUE> triplet')
    put('SMMU_ACTLR_DT', actlr[2], 'kgsl-smmu qcom,actlr value (the board writes SMMU_ACTLR)')
    put('SMMU_ACTLR', SMMU_ACTLR, 'the subset of the DT value that stuck under the 13T hypervisor; re-measure')
    bits = fuse.u32s('bits')
    offset, length = fuse.reg()[0]
    if bits[0] + bits[1] > length * 8:
        fail('gpu_speed_bin bits run past its cell')
    put('QFPROM_SPEEDBIN_OFFSET', offset, f'{fuse.path()} reg')
    put('SPEEDBIN_SHIFT', bits[0], f'{fuse.name} bits[0]')
    put('SPEEDBIN_BITS', bits[1], f'{fuse.name} bits[1]')
    ddr = gpu.u32s('qcom,bus-table-ddr')
    put('DDR_KBPS', ddr, 'kgsl-3d0 qcom,bus-table-ddr')
    put('CNOC_LEVELS', gpu.u32s('qcom,bus-table-cnoc'), 'kgsl-3d0 qcom,bus-table-cnoc')
    table = gmu.u32s('qcom,gmu-freq-table')
    if len(table) != 4:
        fail('qcom,gmu-freq-table is not two <Hz vlvl> pairs')
    put('GMU_KHZ', [table[0] // 1000, table[2] // 1000], 'gmu qcom,gmu-freq-table rates')
    put('GMU_VLVL', [table[1], table[3]], 'gmu qcom,gmu-freq-table levels')
    put('UBWC_MODE', gpu.u32('qcom,ubwc-mode'), 'kgsl-3d0 qcom,ubwc-mode')
    put('MIN_ACCESS_LENGTH', gpu.u32('qcom,min-access-length'), 'kgsl-3d0 qcom,min-access-length')
    bins = level_bins(gpu, len(ddr))
    return out, bins, common_levels(bins)


def c_levels(levels):
    # Adreno830Level: {khz, vlvl, bus_min, bus, bus_max, reserved, acd}.
    return '{' + ', '.join(f'{{{l["khz"]}u, {l["vlvl"]:#x}u, {l["bus_min"]}u, {l["bus"]}u, {l["bus_max"]}u, 0u, {l["acd"]:#010x}u}}'
                           for l in levels) + '}'


def render(out, bins, common):
    lines = ['// Generated by scripts/prepare-axrpuck-gpu-inputs.py from captures/platform/niobe_live.dtb; do not edit.',
             '// Adreno830Board inputs of the puck\'s Adreno 831 (niobe, gen8_4_0); package/AxrpuckGpuBoard.cpp fills the board.',
             '#pragma once', '']

    def number(name, value):
        return f'{value:#x}' if value > 9 else str(value)

    for name, (value, note) in out.items():
        macro = 'AXRPUCK_GPU_' + name
        if isinstance(value, tuple):
            lines.append(f'#define {macro} {{{value[0]:#x}ull, {value[1]:#x}ull}}   // {note}')
        elif isinstance(value, list):
            lines.append(f'#define {macro} {{{", ".join(number(name, v) for v in value)}}}   // {note}')
            lines.append(f'#define {macro}_COUNT {len(value)}')
        else:
            lines.append(f'#define {macro} {number(name, value)}   // {note}')
    lines += ['', f'#define AXRPUCK_GPU_BIN_COUNT {len(bins)}   // qcom,gpu-pwrlevel-bins, DT order']
    for i, b in enumerate(bins):
        lines.append(f'#define AXRPUCK_GPU_BIN{i}_LEVELS {c_levels(b["levels"])}   // {b["name"]}, ascending')
        lines.append(f'#define AXRPUCK_GPU_BIN{i}_COUNT {len(b["levels"])}')
    lines.append('#define AXRPUCK_GPU_BIN_SPEED {' + ', '.join(f'{b["speed_bin"]:#x}' for b in bins) + '}')
    lines.append('#define AXRPUCK_GPU_BIN_SKU_COUNT {' + ', '.join(str(len(b['skus'])) for b in bins) + '}')
    lines.append('#define AXRPUCK_GPU_BIN_SKU {' + ', '.join(
        '{' + ', '.join(f'{s:#x}' for s in (b['skus'] + [0] * MAX_SKUS)[:MAX_SKUS]) + '}' for b in bins) + '}')
    lines.append('#define AXRPUCK_GPU_BIN_INITIAL {' + ', '.join(str(b['initial']) for b in bins) + '}   // DT index, 0 = fastest')
    lines.append(f'#define AXRPUCK_GPU_COMMON_LEVEL_COUNT {len(common)}   // ascending levels every bin shares '
                 f'(up to {common[-1]["khz"] // 1000} MHz)')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--live-dtb', type=Path, default=LIVE)
    parser.add_argument('--check', action='store_true', help='compare with the committed header instead of writing it')
    args = parser.parse_args()
    out, bins, common = values(read_fdt(args.live_dtb.read_bytes()))
    text = render(out, bins, common)
    if args.check:
        if not OUTPUT.is_file() or OUTPUT.read_text() != text:
            fail(f'{OUTPUT.relative_to(DEVICE)} is out of date; run without --check')
        print(f'PASS: {OUTPUT.relative_to(DEVICE)} matches {args.live_dtb.name}')
        return
    OUTPUT.write_text(text)
    print(f'wrote {OUTPUT.relative_to(DEVICE)}: {len(out)} inputs, {len(bins)} bins '
          f'({", ".join(str(len(b["levels"])) for b in bins)} levels), {len(common)} common levels')


if __name__ == '__main__':
    main()
