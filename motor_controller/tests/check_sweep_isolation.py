"""Check ARM object code/relocations and ISR math after the two firmware builds.

This is a static isolation check, not a substitute for hardware WCET measurement.
"""
import argparse
from pathlib import Path
import re
import struct


def elf_sections(path):
    data = path.read_bytes()
    assert data[:6] == b'\x7fELF\x01\x01', 'Expected little-endian ELF32'
    offset = struct.unpack_from('<I', data, 32)[0]
    size, count, names = struct.unpack_from('<HHH', data, 46)
    headers = [struct.unpack_from('<10I', data, offset + i * size) for i in range(count)]
    strings = data[headers[names][4]:headers[names][4] + headers[names][5]]
    def name(table, start):
        return table[start:table.index(b'\0', start)].decode()
    result = {}
    for idx, h in enumerate(headers):
        payload = data[h[4]:h[4] + h[5]]
        relocations = []
        for rel in headers:
            if rel[1] != 9 or rel[7] != idx:
                continue
            sym = headers[rel[6]]
            st = headers[sym[6]]
            symnames = data[st[4]:st[4] + st[5]]
            for pos in range(rel[4], rel[4] + rel[5], 8):
                address, info = struct.unpack_from('<II', data, pos)
                symname = struct.unpack_from('<I', data, sym[4] + (info >> 8) * sym[9])[0]
                relocations.append((address, info & 255, name(symnames, symname)))
        result[name(strings, h[0])] = (payload, relocations)
    return result


p = argparse.ArgumentParser()
p.add_argument('--default-build', type=Path, required=True)
p.add_argument('--enabled-build', type=Path, required=True)
a = p.parse_args()
normal = elf_sections(a.default_build / 'foc.o')
diagnostic = elf_sections(a.enabled_build / 'foc.o')
for function in ('foc_apply_voltage', 'foc_current', 'foc_modulate_voltage_sincos'):
    section = 'i.' + function
    assert normal[section] == diagnostic[section], function + ' differs between builds'
    print('PASS identical code and relocations:', function, len(normal[section][0]), 'bytes')
for section, (_, relocations) in normal.items():
    assert not any('sweep' in symbol for _, _, symbol in relocations), section
print('PASS default FOC object has no sweep references')
assert 'i.foc_control_run' in normal and 'i.foc_control_run' not in diagnostic
for build, variant in ((a.default_build, normal), (a.enabled_build, diagnostic)):
    assert not any('foc_ident_' in symbol for _, relocs in variant.values() for _, _, symbol in relocs)
    entry_symbols = {symbol for _, _, symbol in variant['i.foc_control_loop'][1]}
    assert 'foc_fsm_loop' in entry_symbols
    assert not entry_symbols.intersection({'foc_control_run', 'foc_run_running', 'foc_current', 'foc_sweep_run_isr'})
    fsm = elf_sections(build / 'foc_fsm.o')
    assert any(symbol == 'foc_ident_run_isr' for _, relocs in fsm.values() for _, _, symbol in relocs)
    assert any(symbol == 'foc_run_running' for _, relocs in fsm.values() for _, _, symbol in relocs)
    assert any(symbol == 'cal_alignment_step' for _, relocs in fsm.values() for _, _, symbol in relocs)
    assert not any('sweep' in symbol for _, relocs in fsm.values() for _, _, symbol in relocs)
    # Foreground request may arm; the ISR dispatch functions must not.
    for name, (_, relocs) in fsm.items():
        if name in ('i.foc_fsm_loop', 'i.foc_fsm_on_run', 'i.foc_fsm_on_enter'):
            assert not any(symbol in ('motor_arm', 'motor_sync_arm_with_mode') for _, _, symbol in relocs)
    setter = fsm['i.foc_fsm_next_state'][1]
    assert all(symbol == 'motor_runtime' for _, _, symbol in setter), setter
    adapter = elf_sections(build / 'foc_identification.o')
    assert not any(symbol.startswith(('foc_fsm_', 'mc_')) or symbol in ('motor_arm', 'motor_disarm', 'motor_shutdown')
                   for _, relocs in adapter.values() for _, _, symbol in relocs)
    alignment = elf_sections(build / 'foc_calibration.o')
    for name, (_, relocs) in alignment.items():
        if name.startswith('i.cal_alignment_') or name in ('i.advance', 'i.finish', 'i.fail', 'i.commit'):
            assert not any(symbol in ('delay_ms', 'motor_arm', 'motor_disarm', 'motor_shutdown', 'foc_sense_update') or
                           symbol.startswith(('foc_fsm_', 'mc_', 'can_')) for _, _, symbol in relocs), name
for obj in ('ident_engine.o', 'foc_identification.o', 'ident_protocol.o', 'foc_fsm.o', 'foc_calibration.o'):
    # ARMCC .comment records the command line, including the deliberately
    # different -D value. Compare code/data/relocations, not that build metadata.
    before = elf_sections(a.default_build / obj)
    after = elf_sections(a.enabled_build / obj)
    before.pop('.comment', None); after.pop('.comment', None)
    assert before == after, obj
print('PASS calibration objects identical in both builds; normal/sweep RUNNING dispatch remains separate')
print('PASS FSM owns normal/sweep/identification dispatch; FSM has no sweep dependency or ISR arm call')
print('PASS state setter has no lifecycle calls; identification adapter has no FSM/MC callbacks or driver lifecycle calls')

disasm = (a.enabled_build / 'sweep_engine.disasm.txt').read_text()
sections = re.split(r"\*\* Section #\d+ '([^']+)'[^\n]*\n", disasm)
for section in ('i.sweep_engine_step', 'i.reset_phase', 'i.step_chirp'):
    if section not in sections: continue  # compiler may inline the helper
    body = sections[sections.index(section) + 1]
    assert not re.search(r'VDIV|__aeabi_|__hardfp_|\b(?:sinf|cosf|powf|sqrtf)\b', body), section
print('PASS engine ISR step/phase reset: no division, software double, or libm calls')

chirp = (a.enabled_build / 'sweep_chirp.disasm.txt').read_text()
parts = re.split(r"\*\* Section #\d+ '([^']+)'[^\n]*\n", chirp)
for section in ('i.sweep_chirp_step', 'i.sweep_chirp_reset', 'i.sine_phase'):
    if section not in parts:  # helper may be inlined by ARMCC
        continue
    body = parts[parts.index(section)+1]
    assert not re.search(r'VDIV|__aeabi_|__hardfp_|\b(?:sinf|cosf|powf|sqrtf)\b', body), section
print('PASS chirp ISR DDS/envelope/reset: no division, software double, or libm calls')
