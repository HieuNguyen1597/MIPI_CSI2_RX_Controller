#!/usr/bin/env python3
# File        : gen_ral.py
# Description : Builds the UVM register model of the CSR map from the CSR workbook and the changes
#               in csr_delta.txt, after checking the workbook against the register tables of the
#               MAS. Python 3 standard library only.
#
#   python3 gen_ral.py [--xlsx FILE] [--mas DIR] [--delta FILE] [--out FILE] [--check]
#
# Every difference between the workbook (with the changes applied) and the MAS is listed; the
# script then exits with 1 and writes nothing. --check runs the comparison only.

import argparse
import fnmatch
import os
import re
import sys
import zipfile
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
VERIF = os.path.dirname(HERE)
NS = '{http://schemas.openxmlformats.org/spreadsheetml/2006/main}'
NS_R = '{http://schemas.openxmlformats.org/officeDocument/2006/relationships}'
ACCESS_UVM = {'RO': 'RO', 'RW': 'RW', 'WO': 'WO', 'RW1C': 'W1C'}
HEX = r'0x[0-9A-Fa-f_]+'


def to_int(text):
    return int(text.replace('_', ''), 16)


# ----------------------------------------------------------------------------------------------
# Workbook
# ----------------------------------------------------------------------------------------------

def read_sheets(path):
    """Returns {sheet name: [row as a list of cell strings]}."""
    z = zipfile.ZipFile(path)
    strings = []
    if 'xl/sharedStrings.xml' in z.namelist():
        for si in ET.fromstring(z.read('xl/sharedStrings.xml')).iter(NS + 'si'):
            strings.append(''.join(t.text or '' for t in si.iter(NS + 't')))
    rels = {}
    for rel in ET.fromstring(z.read('xl/_rels/workbook.xml.rels')):
        rels[rel.get('Id')] = rel.get('Target').lstrip('/')
    sheets = {}
    for sh in ET.fromstring(z.read('xl/workbook.xml')).iter(NS + 'sheet'):
        target = rels[sh.get(NS_R + 'id')]
        if not target.startswith('xl/'):
            target = 'xl/' + target
        rows = []
        for row in ET.fromstring(z.read(target)).iter(NS + 'row'):
            cells = {}
            for c in row.iter(NS + 'c'):
                letters = re.match(r'[A-Z]+', c.get('r')).group(0)
                col = 0
                for ch in letters:
                    col = col * 26 + ord(ch) - 64
                v = c.find(NS + 'v')
                if c.get('t') == 's' and v is not None:
                    val = strings[int(v.text)]
                elif c.get('t') == 'inlineStr':
                    val = ''.join(t.text or '' for t in c.iter(NS + 't'))
                else:
                    val = v.text if v is not None else ''
                cells[col - 1] = val.strip()
            if cells:
                rows.append([cells.get(i, '') for i in range(max(cells) + 1)] + [''] * 8)
        sheets[sh.get('name')] = rows
    return sheets


def parse_bits(text):
    m = re.fullmatch(r'\[(\d+)(?::(\d+))?\]', text.replace(' ', ''))
    if not m:
        return None
    msb = int(m.group(1))
    lsb = int(m.group(2)) if m.group(2) else msb
    return msb, lsb


def read_workbook(path, errors):
    sheets = read_sheets(path)
    regs, reserved = [], []
    mmap = {}
    for r in sheets['Memory Map']:
        sym, off, acc, rst = r[3], r[4], r[5], r[6]
        if r[2] == 'Reserved' and re.fullmatch(HEX, off):
            reserved.append(to_int(off))
        elif sym and re.fullmatch(HEX, off):
            mmap[sym] = (to_int(off), acc, to_int(rst))
    cur = None
    for r in sheets['Register Definition']:
        if r[0] and re.fullmatch(HEX, r[1]):
            cur = {'sym': r[0], 'offset': to_int(r[1]), 'reset': to_int(r[5]), 'fields': [],
                   'slot': None}
            regs.append(cur)
        elif cur is not None and r[2] and r[3]:
            bits = parse_bits(r[3])
            if bits is None:
                errors.append('%s.%s: bit range "%s" not understood' % (cur['sym'], r[2], r[3]))
                continue
            reset = None if r[5] in ('-', '') else int(r[5], 16)
            cur['fields'].append({'name': r[2], 'msb': bits[0], 'lsb': bits[1], 'access': r[4],
                                  'reset': reset, 'lane': None, 'param': None, 'const': False})
    # Consistency of the two sheets and of each register with its fields.
    for reg in regs:
        if reg['sym'] not in mmap:
            errors.append('%s: on Register Definition, not on Memory Map' % reg['sym'])
            continue
        off, acc, rst = mmap.pop(reg['sym'])
        reg['access'] = acc
        if off != reg['offset']:
            errors.append('%s: offset 0x%02X on Memory Map, 0x%02X on Register Definition'
                          % (reg['sym'], off, reg['offset']))
        if rst != reg['reset']:
            errors.append('%s: reset 0x%08X on Memory Map, 0x%08X on Register Definition'
                          % (reg['sym'], rst, reg['reset']))
        used, total = 0, 0
        for f in reg['fields']:
            mask = ((1 << (f['msb'] - f['lsb'] + 1)) - 1) << f['lsb']
            if used & mask:
                errors.append('%s.%s overlaps another field' % (reg['sym'], f['name']))
            used |= mask
            total |= (f['reset'] or 0) << f['lsb']
        if total != reg['reset']:
            errors.append('%s: reset 0x%08X, fields give 0x%08X'
                          % (reg['sym'], reg['reset'], total))
        kinds = set(f['access'] for f in reg['fields'] if f['name'] != 'Reserved')
        derived = kinds.pop() if len(kinds) == 1 else 'Mixed'
        if derived != acc:
            errors.append('%s: access %s, fields give %s' % (reg['sym'], acc, derived))
    for sym in mmap:
        errors.append('%s: on Memory Map, not on Register Definition' % sym)
    return regs, reserved


# ----------------------------------------------------------------------------------------------
# Changes
# ----------------------------------------------------------------------------------------------

def apply_delta(path, regs, errors):
    by_sym = {r['sym']: r for r in regs}
    applied = []
    for n, line in enumerate(open(path, encoding='utf-8'), 1):
        body, _, source = line.partition(';')
        tok = body.split()
        if not tok or tok[0].startswith('#'):
            continue
        where = '%s:%d' % (os.path.basename(path), n)
        if len(tok) != 3 or not source.strip():
            errors.append('%s: expected "<kind> <target> <value> ; <source>"' % where)
            continue
        kind, target, value = tok
        sym, _, fld = target.partition('.')
        reg = by_sym.get(sym)
        if reg is None:
            errors.append('%s: no register %s' % (where, sym))
            continue
        fields = [f for f in reg['fields'] if fnmatch.fnmatchcase(f['name'], fld)] if fld else []
        if fld and not fields:
            errors.append('%s: no field %s' % (where, target))
            continue
        if kind == 'rename':
            fields[0]['name'] = value
        elif kind == 'slot':
            reg['slot'] = int(value)
        elif kind == 'lane':
            for f in fields:
                f['lane'] = int(value)
        elif kind == 'param':
            if fields[0]['access'] != 'RO' or fields[0]['reset'] is not None:
                errors.append('%s: %s is not a read-back field' % (where, target))
            fields[0]['param'] = value
        elif kind == 'const':
            fields[0]['const'] = True
        else:
            errors.append('%s: unknown kind %s' % (where, kind))
            continue
        applied.append('%-7s %-28s %-22s %s' % (kind, target, value, source.strip()))
    for reg in regs:
        for f in reg['fields']:
            if f['reset'] is None and f['param'] is None:
                errors.append('%s.%s: no reset value and no parameter' % (reg['sym'], f['name']))
    return applied


# ----------------------------------------------------------------------------------------------
# Comparison with the MAS
# ----------------------------------------------------------------------------------------------

def md_tables(text):
    """Yields (title, header cells, rows of cells) of every Markdown table."""
    lines = text.splitlines()
    i, title = 0, ''
    while i < len(lines):
        m = re.match(r'\*\*(Table [^*]+)\*\*', lines[i].strip())
        if m:
            title = m.group(1)
        if lines[i].startswith('|'):
            block = []
            while i < len(lines) and lines[i].startswith('|'):
                block.append([c.strip().strip('*').strip() for c in lines[i].strip()[1:-1]
                              .split('|')])
                i += 1
            rows = [b for b in block[1:] if not all(re.fullmatch(r'-*', c) for c in b)]
            yield title, block[0], rows
            title = ''
            continue
        i += 1


def bit_ranges(text):
    """Bit positions in text such as "bit 13", "[3:0]", "bits 0, 1", "[1:0], [3:2]"."""
    out = [(int(a), int(b) if b else int(a)) for a, b in
           re.findall(r'\[\s*(\d+)\s*(?::\s*(\d+))?\s*\]', text)]
    if not out:
        m = re.search(r'\bbits?\s+(\d+(?:\s*:\s*\d+)?(?:\s*(?:,|and)\s*\d+)*)', text)
        if m:
            spec = m.group(1)
            if ':' in spec:
                a, b = spec.split(':')
                out = [(int(a), int(b))]
            else:
                out = [(int(x), int(x)) for x in re.findall(r'\d+', spec)]
    return out


class Checker:
    def __init__(self, regs, reserved):
        self.regs = {r['sym']: r for r in regs}
        self.reserved = reserved
        self.diffs = []
        self.count = 0

    def field(self, sym, name):
        for f in self.regs[sym]['fields']:
            if f['name'] == name:
                return f
        return None

    def offset(self, where, sym, off):
        self.count += 1
        if self.regs[sym]['offset'] != off:
            self.diffs.append('%s: %s at 0x%02X, workbook 0x%02X'
                              % (where, sym, off, self.regs[sym]['offset']))

    def bits(self, where, sym, name, msb, lsb, strict=True):
        f = self.field(sym, name)
        if f is None:
            # Outside a table the register named last may not own the field: only a name that
            # is a field of no register at all is reported.
            known = any(self.field(s, name) for s in self.regs)
            if strict or (not known and '_' in name):
                self.diffs.append('%s: %s.%s not in the workbook' % (where, sym, name))
            return
        self.count += 1
        if (max(msb, lsb), min(msb, lsb)) != (f['msb'], f['lsb']):
            self.diffs.append('%s: %s.%s at [%d:%d], workbook [%d:%d]'
                              % (where, sym, name, max(msb, lsb), min(msb, lsb), f['msb'],
                                 f['lsb']))

    def register_summary(self, path):
        text = open(path, encoding='utf-8').read()
        seen = set()
        for title, head, rows in md_tables(text):
            if not title.startswith('Table 8-3'):
                continue
            for r in rows:
                if len(r) < 6 or not re.fullmatch(HEX, r[1]):
                    continue
                sym, where = r[2], 'MAS Table 8-3 ' + r[2]
                seen.add(sym)
                if sym not in self.regs:
                    self.diffs.append('%s: not in the workbook' % where)
                    continue
                reg = self.regs[sym]
                self.offset(where, sym, to_int(r[1]))
                self.count += 2
                if r[4] != reg['access']:
                    self.diffs.append('%s: access %s, workbook %s' % (where, r[4], reg['access']))
                if to_int(r[5]) != reg['reset']:
                    self.diffs.append('%s: reset %s, workbook 0x%08X' % (where, r[5], reg['reset']))
                if sym == 'LANE_STATUS':
                    self.lane_layout(where, r[6])
        for sym in self.regs:
            if sym not in seen:
                self.diffs.append('MAS Table 8-3: %s missing' % sym)
        m = re.search(r'Offsets ((?:%s(?:, | and )?)+) are reserved' % HEX, text)
        mas_res = sorted(to_int(x) for x in re.findall(HEX, m.group(1))) if m else []
        self.count += 1
        if mas_res != sorted(self.reserved):
            self.diffs.append('MAS 8: reserved offsets %s, workbook %s'
                              % ([hex(x) for x in mas_res], [hex(x) for x in self.reserved]))
        self.slots(text)

    def lane_layout(self, where, text):
        for name, k in re.findall(r'lane[Xx]_(\w+) at (?:bit )?8x(?:\+(\d))?', text):
            for x in range(4):
                bit = 8 * x + int(k or 0)
                self.bits(where, 'LANE_STATUS', 'lane%d_%s' % (x, name), bit, bit)
        m = re.search(r'bits \[8x\+7:8x\+4\] are reserved', text)
        self.count += 1
        if not m:
            self.diffs.append('%s: reserved bits of each lane not found' % where)

    def slots(self, text):
        m = re.search(r'With N_EXTRACT = 1, (.*?) are also reserved; with N_EXTRACT = 0, '
                      r'(%s) to (%s) are reserved' % (HEX, HEX), text)
        self.count += 1
        if not m:
            self.diffs.append('MAS 8: reserved offsets per N_EXTRACT not found')
            return
        mas = {1: sorted(to_int(x) for x in re.findall(HEX, m.group(1))),
               0: [o for o in range(to_int(m.group(2)), to_int(m.group(3)) + 1, 4)]}
        for n in (0, 1):
            ours = sorted(r['offset'] for r in self.regs.values()
                          if r['slot'] is not None and r['slot'] >= n)
            if ours != mas[n]:
                self.diffs.append('MAS 8: N_EXTRACT = %d reserves %s, model %s'
                                  % (n, [hex(x) for x in mas[n]], [hex(x) for x in ours]))

    def block_tables(self, name, text):
        for title, head, rows in md_tables(text):
            where = 'MAS %s %s' % (name, title.split(':')[0] or 'table')
            lower = [h.lower() for h in head]
            m = re.search(r'(\w+) \((%s)\) Bit Assignment' % HEX, title)
            if m and m.group(1) in self.regs:
                sym = m.group(1)
                self.offset(where, sym, to_int(m.group(2)))
                for r in rows:
                    rng = bit_ranges(r[0])
                    if rng:
                        self.bits(where, sym, r[1], *rng[0])
            elif 'register' in lower and 'field' in lower and 'offset/bit' in lower:
                ir, iff, io = lower.index('register'), lower.index('field'), \
                    lower.index('offset/bit')
                sym = None
                for r in rows:
                    sym = r[ir] or sym
                    if sym not in self.regs:
                        continue
                    mo = re.match(HEX, r[io])
                    if mo:
                        self.offset(where, sym, to_int(mo.group(0)))
                    names = [x for x in re.split(r',\s*|\s+and\s+', r[iff]) if x]
                    rng = bit_ranges(r[io][mo.end():] if mo else r[io])
                    if len(names) == len(rng):
                        for f, b in zip(names, rng):
                            self.bits(where, sym, f, *b)
            else:
                for i, h in enumerate(head):
                    sym = h.split(' field')[0] if h.endswith(' field') else None
                    if sym in self.regs and 'bit' in lower:
                        ib = lower.index('bit')
                        for r in rows:
                            if re.fullmatch(r'\d+', r[ib]):
                                self.bits(where, sym, r[i], int(r[ib]), int(r[ib]))

    def free_text(self, name, text):
        syms = '|'.join(sorted(self.regs, key=len, reverse=True))
        for line in text.splitlines():
            if line.startswith('|'):
                continue
            where = 'MAS %s text' % name
            for sym, off in re.findall(r'\b(%s)\s*\((%s)' % (syms, HEX), line):
                self.offset(where, sym, to_int(off))
            for sym, fld, rest in re.findall(r'\b(%s)\.([a-z]\w*)\s*\((%s[^)]*)\)'
                                             % (syms, HEX), line):
                rng = bit_ranges(rest)
                if rng:
                    self.bits(where, sym, fld, *rng[0])
            # "REG (0xNN) field (bit n)": a field of the register named last before it.
            marks = [(m.start(), m.group(1)) for m in
                     re.finditer(r'\b(%s)\b' % syms, line)]
            for m in re.finditer(r'\b([a-z]\w+) (?:\((?:bits? ?)?(\d+)(?::(\d+))?[,)]|at '
                                 r'\[(\d+):(\d+)\])', line):
                before = [s for p, s in marks if p < m.start()]
                if not before:
                    continue
                msb = int(m.group(2) or m.group(4))
                lsb = int(m.group(3) or m.group(5) or msb)
                self.bits(where, before[-1], m.group(1), msb, lsb, strict=False)

    def mas(self, mas_dir):
        self.register_summary(os.path.join(mas_dir, '08_registers.md'))
        for fn in sorted(os.listdir(mas_dir)):
            if re.match(r'(06_|07_|09_)', fn):
                text = open(os.path.join(mas_dir, fn), encoding='utf-8').read()
                self.block_tables(fn[:-3], text)
                self.free_text(fn[:-3], text)


# ----------------------------------------------------------------------------------------------
# SystemVerilog
# ----------------------------------------------------------------------------------------------

SV_HEAD = '''\
// File        : csi2rx_reg_pkg.sv
// Description : Register model of the CSR map, generated by scripts/gen_ral.py from
//               %s
//               and scripts/csr_delta.txt. Do not edit; run "make ral" instead.
//               csi2rx_reg_block::build_model() takes the parameters of the DUT: the slots of the
//               field extractor that are not built have no register, the LANE_STATUS fields of
//               lanes not built read 0, and the parameter read-backs reset to the built values.
`timescale 1ns/1fs

package csi2rx_reg_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  // PROTOCOL_CONFIG lane-count encoding: 1, 2, 4 lanes = 00, 01, 11.
  function automatic int unsigned lane_code(int unsigned lanes);
    return (lanes >= 4) ? 3 : lanes - 1;
  endfunction

  // A WO field issues a command and reads 0, so its mirror returns to 0 after each write.
  class csi2rx_reg_self_clear_cb extends uvm_reg_cbs;
    `uvm_object_utils(csi2rx_reg_self_clear_cb)
    function new(string name = "csi2rx_reg_self_clear_cb");
      super.new(name);
    endfunction
    virtual function void post_predict(input uvm_reg_field fld, input uvm_reg_data_t previous,
                                       inout uvm_reg_data_t value, input uvm_predict_e kind,
                                       input uvm_path_e path, input uvm_reg_map map);
      if (kind == UVM_PREDICT_WRITE) value = 0;
    endfunction
  endclass

  // Common part of every register. reserved_mask has a 1 for each bit with no field; the par_*
  // members are the parameters of the DUT the fields depend on.
  class csi2rx_reg extends uvm_reg;
    int unsigned par_max_lanes       = 4;
    int unsigned par_max_outstanding = 8;
    bit [31:0]   reserved_mask;
    string       access;   // access type of the register in the CSR map

    function new(string name, int unsigned n_bits = 32);
      super.new(name, n_bits, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
    endfunction

    protected function uvm_reg_field new_field(string name, int unsigned size, int unsigned lsb,
                                               string acc, bit volatile, uvm_reg_data_t reset);
      uvm_reg_field f = uvm_reg_field::type_id::create(name);
      f.configure(this, size, lsb, acc, volatile, reset, 1'b1, acc == "RW", 1'b0);
      if (acc == "WO") begin
        csi2rx_reg_self_clear_cb cb = new("self_clear");
        uvm_reg_field_cb::add(f, cb);
      end
      return f;
    endfunction
  endclass
'''


def sv_regs(regs):
    out = []
    for reg in regs:
        cls = 'csi2rx_reg_' + reg['sym'].lower()
        fields = [f for f in reg['fields'] if f['name'] != 'Reserved']
        used = 0
        for f in fields:
            used |= ((1 << (f['msb'] - f['lsb'] + 1)) - 1) << f['lsb']
        out.append('')
        out.append('  // 0x%02X %s, %s' % (reg['offset'], reg['sym'], reg['access']))
        out.append('  class %s extends csi2rx_reg;' % cls)
        out.append('    `uvm_object_utils(%s)' % cls)
        for f in fields:
            out.append('    uvm_reg_field %s;' % f['name'])
        out.append('    function new(string name = "%s");' % reg['sym'].lower())
        out.append('      super.new(name);')
        out.append("      reserved_mask = 32'h%08X;" % (~used & 0xFFFFFFFF))
        out.append('      access        = "%s";' % reg['access'])
        out.append('    endfunction')
        out.append('    virtual function void build();')
        for f in fields:
            acc = ACCESS_UVM[f['access']]
            volatile = f['access'] in ('RO', 'RW1C') and not f['const'] and not f['param']
            if f['param']:
                reset = re.sub(r'\b(max_lanes|max_outstanding)\b', r'par_\1', f['param'])
            else:
                reset = "32'h%X" % f['reset']
            if f['lane'] is not None:
                vol = 'par_max_lanes > %d' % f['lane']
            else:
                vol = "1'b%d" % volatile
            head = '      %s = new_field(' % f['name']
            args = ['"%s"' % f['name'], str(f['msb'] - f['lsb'] + 1), str(f['lsb']),
                    '"%s"' % acc]
            line = head + ', '.join(args + [vol, reset]) + ');'
            if len(line) > 100:
                line = head + ', '.join(args) + ',\n' + ' ' * len(head) + vol + ', ' + reset + ');'
            out.append(line)
        out.append('    endfunction')
        out.append('  endclass')
    return out


def sv_block(regs):
    out = ['', '  class csi2rx_reg_block extends uvm_reg_block;',
           '    `uvm_object_utils(csi2rx_reg_block)']
    for reg in regs:
        out.append('    csi2rx_reg_%-22s %s;' % (reg['sym'].lower(), reg['sym'].lower()))
    out += ['',
            '    protected int unsigned m_max_lanes;',
            '    protected int unsigned m_max_outstanding;',
            '',
            '    function new(string name = "csi2rx_reg_block");',
            '      super.new(name, UVM_NO_COVERAGE);',
            '    endfunction',
            '',
            '    protected function void add(csi2rx_reg rg, uvm_reg_addr_t offset);',
            '      rg.par_max_lanes       = m_max_lanes;',
            '      rg.par_max_outstanding = m_max_outstanding;',
            '      rg.configure(this);',
            '      rg.build();',
            '      default_map.add_reg(rg, offset, "RW");',
            '    endfunction',
            '',
            '    // Builds the registers of a DUT with these parameter values.',
            '    function void build_model(int unsigned max_lanes, int unsigned n_extract,',
            '                              int unsigned max_outstanding);',
            '      m_max_lanes       = max_lanes;',
            '      m_max_outstanding = max_outstanding;',
            "      default_map = create_map(\"map\", 'h0, 4, UVM_LITTLE_ENDIAN, 1);"]
    for reg in regs:
        name = reg['sym'].lower()
        line = "%s = new(\"%s\"); add(%s, 'h%02X);" % (name, name, name, reg['offset'])
        if reg['slot'] is not None:
            out.append('      if (n_extract > %d) begin' % reg['slot'])
            out.append('        ' + line)
            out.append('      end')
        else:
            out.append('      ' + line)
    out += ['    endfunction', '  endclass', '', 'endpackage']
    return out


def main():
    ap = argparse.ArgumentParser(description='Register model from the CSR workbook.')
    ap.add_argument('--xlsx', default=os.path.join(
        VERIF, '..', 'docs', 'specs', 'FTEL_IP_MIPI_CSI2_RX_CONTROLLER_CSR_V1_5.xlsx'))
    ap.add_argument('--mas', default=os.path.join(VERIF, '..', 'docs', 'specs', 'MAS_v1.5_md'))
    ap.add_argument('--delta', default=os.path.join(HERE, 'csr_delta.txt'))
    ap.add_argument('--out', default=os.path.join(VERIF, 'tb', 'ral', 'csi2rx_reg_pkg.sv'))
    ap.add_argument('--check', action='store_true', help='compare only, write nothing')
    args = ap.parse_args()

    errors = []
    regs, reserved = read_workbook(args.xlsx, errors)
    applied = apply_delta(args.delta, regs, errors)
    print('workbook: %s, %d registers, %d reserved offsets'
          % (os.path.basename(args.xlsx), len(regs), len(reserved)))
    print('changes applied:')
    for a in applied:
        print('  ' + a)
    chk = Checker(regs, reserved)
    chk.mas(args.mas)
    print('MAS comparison: %d items checked, %d differences' % (chk.count, len(chk.diffs)))
    for e in errors + chk.diffs:
        print('  ' + e)
    if errors or chk.diffs:
        print('not written: every difference must be resolved or listed in %s'
              % os.path.basename(args.delta))
        return 1
    if not args.check:
        text = SV_HEAD % os.path.basename(args.xlsx)
        text += '\n'.join(sv_regs(regs) + sv_block(regs)) + '\n'
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, 'w', encoding='utf-8', newline='\n') as fh:
            fh.write(text)
        print('written: %s' % args.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
