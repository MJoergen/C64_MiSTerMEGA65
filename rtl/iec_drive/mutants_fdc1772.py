#!/usr/bin/env python3
"""Mutants of the step rate of fdc1772.v in physical mode (MJoergen/C64MEGA65
issue #257, part E) that the benches of this directory have to reject.

Each mutant is a textual patch of fdc1772.v (every pattern must occur exactly
once). A mutant of the physical path runs tb_fdc1772_physical.sv with
+only25 +only26 +stopfail (the groups of the step rate and of the verify
option) and is rejected when that run fails. A mutant of the image path runs
tb_fdc1772_image_golden.sv with -DFDC_WR_PORTS and is rejected when its
transcript differs from tb_fdc1772_image_golden.txt. First the unmodified
fdc1772.v runs both (both must pass). One line per run, then RESULT: PASS
when the unmodified file passes and every mutant is rejected.

Usage: python3 -I mutants_fdc1772.py <absolute scratch dir> [name ...]
       JOBS=n runs n simulations at the same time (default 1).
       --equivalent runs the equivalent mutants below instead (each has to
       survive; they take as long as the unmodified runs).
Icarus Verilog (iverilog, vvp) with -g2012. Wall time: 47 minutes with
JOBS=2, on a shared machine; the runs add up to 91 minutes (the unmodified
groups 25 and 26 take 8 minutes, a golden trace 9 to 11, a mutant of the
physical path 0.5 to 9).

Equivalent mutants (they change nothing that can be observed; not run by
default):
  eq_reset_only_FI   the reset of seek_state only in the Force Interrupt
                     branch instead of at every accepted command. Every other
                     command is accepted only while BUSY is low, and then
                     seek_state is 0 unless a Force Interrupt left it
                     elsewhere; a Force Interrupt written while BUSY is
                     executed on two clk8m ticks, so the second one resets
                     seek_state also after an acknowledge in the first.
  eq_FI_keeps_count  a Force Interrupt does not clear phys_rate_cnt: the next
                     Type I command clears it when it is accepted, and the
                     count gates nothing else.
  eq_no_reset_clear  floppy_reset does not clear phys_rate_cnt: BUSY is low
                     after the reset, and the next command clears the count.
"""
import os, shutil, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
GATE = "if (phys_mode && phys_rate_cnt != 0) begin"
LOAD = "phys_rate_cnt     <= phys_rate_ticks - 20'd2;"
CLR = "phys_rate_cnt     <= 20'd0;\n\t\t\tif (phys_mode) seek_state <= 2'd0;"

# (name, bench, what, [(old, new), ...]); bench 'phys' or 'golden'
MUTANTS = [
    ('no_pacing', 'phys', 'the rate count does not gate the Type I machine',
     [(GATE, "if (1'b0) begin")]),
    ('gate_state1_only', 'phys', 'the rate count gates only the next request (state 1)',
     [(GATE, "if (phys_mode && phys_rate_cnt != 0 && seek_state == 2'd1) begin")]),
    ('not_after_last', 'phys', 'pacing only while another step follows, none after the last step',
     [(GATE, "if (phys_mode && phys_rate_cnt != 0 && seek_state == 2'd0 && "
             "((cmd[7:4] == 4'b0001 && track != step_to) || (cmd[7:4] == 4'b0000 && !phys_track0_c))) begin")]),
    ('r01_6ms', 'phys', 'code 01 takes 6 ms',
     [("(cmd[1:0]==2'b01)               ? (20'd12*CLK_EN)",
       "(cmd[1:0]==2'b01)               ? (20'd6 *CLK_EN)")]),
    ('table_16bit', 'phys', 'the 16-bit table of the image path (code 01 wraps to 3.8 ms)',
     [(LOAD, "phys_rate_cnt     <= {4'd0, step_rate_clk} - 20'd1;")]),
    ('r10_20ms', 'phys', 'code 10 takes 20 ms (the entry of a WD1770)',
     [("(MODEL == 2 && cmd[1:0]==2'b10) ? (20'd2 *CLK_EN)",
       "(MODEL == 3 && cmd[1:0]==2'b10) ? (20'd2 *CLK_EN)")]),
    ('r11_30ms', 'phys', 'code 11 takes 30 ms (the entry of a WD1770)',
     [("(MODEL == 2)                    ? (20'd3 *CLK_EN)",
       "(MODEL == 3)                    ? (20'd3 *CLK_EN)")]),
    ('one_long', 'phys', 'the count is one tick long',
     [(LOAD, "phys_rate_cnt     <= phys_rate_ticks - 20'd1;")]),
    ('one_short', 'phys', 'the count is one tick short',
     [(LOAD, "phys_rate_cnt     <= phys_rate_ticks - 20'd3;")]),
    ('swap_00_01', 'phys', 'codes 00 and 01 swapped',
     [("(cmd[1:0]==2'b00)               ? (20'd6 *CLK_EN):", "(cmd[1:0]==2'b00)               ? (20'd12*CLK_EN):"),
      ("(cmd[1:0]==2'b01)               ? (20'd12*CLK_EN):", "(cmd[1:0]==2'b01)               ? (20'd6 *CLK_EN):")]),
    ('count_survives', 'phys', 'the rate count survives into the next command',
     [(CLR, "if (phys_mode) seek_state <= 2'd0;")]),
    ('state_survives', 'phys', 'seek_state survives into the next command',
     [(CLR, "phys_rate_cnt     <= 20'd0;")]),
    ('no_ack_bound', 'phys', 'a step is requested again when the count has run out, without the acknowledge',
     [("if (!phys_step_busy) begin\n\t\t\t\t\t\t\tphys_step_outward <= step_dir;",
       "if (!phys_step_busy || phys_rate_cnt == 0) begin\n\t\t\t\t\t\t\tphys_step_outward <= step_dir;")]),
    ('ack_after_rate', 'phys', 'the acknowledge is taken only after the count has run out',
     [("\t\t\tif (phys_step_ack_c != phys_step_ack_serviced) begin",
       "\t\t\tif (phys_step_ack_c != phys_step_ack_serviced && phys_rate_cnt == 0) begin")]),
    ('rate_from_ack', 'phys', 'the rate time runs from the acknowledge instead of from the request',
     [("\t\t\t\t\t\t\t" + LOAD + "\n", ""),
      ("\t\t\t\tif (phys_step_busy) begin\n\t\t\t\t\tphys_step_busy <= 1'b0;\n",
       "\t\t\t\tif (phys_step_busy) begin\n\t\t\t\t\tphys_step_busy <= 1'b0;\n\t\t\t\t\t" + LOAD.replace('     ', '  ') + "\n")]),
    ('count_clkcpu', 'phys', 'the count runs on every clkcpu instead of every clk8m tick',
     [("\t\t// MEGA65 (#257): rate time of the last physical step (see declaration)\n"
       "\t\tif(phys_rate_cnt != 0)\n\t\t\tphys_rate_cnt <= phys_rate_cnt - 20'd1;\n", ""),
      ("\tend else if (clk8m_en) begin\n\t\tsd_card_read <= 0;",
       "\tend else begin if (phys_rate_cnt != 0) phys_rate_cnt <= phys_rate_cnt - 20'd1; end\n"
       "\tif (floppy_reset && clk8m_en) begin\n\t\tsd_card_read <= 0;")]),
    ('single_unpaced', 'phys', 'only Seek and Restore are paced, Step, Step In and Step Out not',
     [(LOAD, "if (!cmd[6] && !cmd[5]) " + LOAD.replace('     ', ' '))]),
    ('extra_tail', 'phys', 'the minimum busy time once more after the last step',
     [("\t\t\t\t\tif (!phys_mode || phys_t1_min_cnt == 14'd0) begin\n\t\t\t\t\t\tbusy <= 1'b0;",
       "\t\t\t\t\tif (phys_mode && phys_step_tally != 0 && !phys_rate_tail) begin phys_rate_tail <= 1'b1; "
       "phys_t1_min_cnt <= PHYS_T1_MIN_TICKS; end else\n\t\t\t\t\tif (!phys_mode || phys_t1_min_cnt == 14'd0) begin\n"
       "\t\t\t\t\t\tphys_rate_tail <= 1'b0;\n\t\t\t\t\t\tbusy <= 1'b0;"),
      ("reg  [19:0] phys_rate_cnt = 20'd0;", "reg  [19:0] phys_rate_cnt = 20'd0;\nreg phys_rate_tail = 1'b0;")]),
    ('verify_ungated', 'phys', 'the count does not hold the verify of a command with V = 1',
     [(GATE, "if (phys_mode && phys_rate_cnt != 0 && !(seek_state == 2'd2 && cmd[2])) begin")]),
    ('image_paced', 'golden', 'the image path paced as well (the gate without phys_mode, a 7 ms count in the image branch)',
     [(GATE, "if (phys_rate_cnt != 0) begin"),
      ("step_rate_cnt <= step_rate_clk;",
       "step_rate_cnt <= step_rate_clk;\n\t\t\t\t\t\tphys_rate_cnt <= phys_rate_ticks + 20'd8000;")]),
    ('reset_unguarded', 'golden', 'the reset of seek_state at an accepted command also in image mode',
     [("\t\t\tif (phys_mode) seek_state <= 2'd0;\n", "\t\t\tseek_state <= 2'd0;\n")]),
]

EQUIVALENT = [
    ('eq_reset_only_FI', 'phys', 'the reset of seek_state only in the Force Interrupt branch',
     [("\t\t\tif (phys_mode) seek_state <= 2'd0;\n", ""),
      ("\t\t\t\tif(cmd[3:2] == 2'b01) irq_at_index <= 1'b1;\n",
       "\t\t\t\tif(cmd[3:2] == 2'b01) irq_at_index <= 1'b1;\n\t\t\t\tif (phys_mode) seek_state <= 2'd0;\n")]),
    ('eq_FI_keeps_count', 'phys', 'a Force Interrupt does not clear the count',
     [(CLR, "if (!cmd_type_4) phys_rate_cnt <= 20'd0;\n\t\t\tif (phys_mode) seek_state <= 2'd0;")]),
    ('eq_no_reset_clear', 'phys', 'floppy_reset does not clear the count',
     [("\t\tphys_rate_cnt   <= 20'd0;\n\t\tphys_step_ack_serviced", "\t\tphys_step_ack_serviced")]),
]


def run(cmd, cwd, log):
    with open(log, 'w') as f:
        return subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT).returncode


def bench(kind, fdc, d):
    """Build and run one bench on the fdc1772.v at path fdc in directory d.
    Returns (passed, first failure or note, seconds)."""
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    t0 = time.time()
    misc = os.path.join(HERE, 'iecdrv_misc.sv')
    log = os.path.join(d, 'run.log')
    if kind == 'phys':
        if run(['iverilog', '-g2012', '-o', 'tb.vvp', os.path.join(HERE, 'tb_fdc1772_physical.sv'), fdc, misc],
               d, os.path.join(d, 'build.log')) != 0:
            return False, 'BUILD FAILED', time.time() - t0
        rc = run(['vvp', 'tb.vvp', '+only25', '+only26', '+stopfail'], d, log)
        txt = open(log).read()
        passed = rc == 0 and '==== PASS' in txt and 'FAIL' not in txt
        fails = [l.strip()[:150] for l in txt.splitlines() if l.startswith('FAIL')]
        return passed, (fails[0] if fails else 'exit %d' % rc), time.time() - t0
    with open(os.path.join(d, 'floppy_iverilog.v'), 'w') as f:
        subprocess.run([sys.executable, '-I', os.path.join(HERE, 'tb_floppy_iverilog.py'),
                        os.path.join(HERE, 'floppy.v')], stdout=f, check=True)
    if run(['iverilog', '-g2012', '-DFDC_WR_PORTS', '-o', 'g.vvp', os.path.join(HERE, 'tb_fdc1772_image_golden.sv'),
            fdc, 'floppy_iverilog.v', misc], d, os.path.join(d, 'build.log')) != 0:
        return False, 'BUILD FAILED', time.time() - t0
    rc = run(['vvp', 'g.vvp', '+trace=trace.txt'], d, log)
    ref = open(os.path.join(HERE, 'tb_fdc1772_image_golden.txt')).read().splitlines()
    got = open(os.path.join(d, 'trace.txt')).read().splitlines() if os.path.exists(os.path.join(d, 'trace.txt')) else []
    if rc == 0 and got == ref:
        return True, 'transcript identical', time.time() - t0
    for i in range(max(len(ref), len(got))):
        if i >= len(ref) or i >= len(got) or ref[i] != got[i]:
            return False, 'transcript differs at line %d (exit %d)' % (i + 1, rc), time.time() - t0
    return False, 'exit %d' % rc, time.time() - t0


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    equiv = '--equivalent' in sys.argv
    if not args or not os.path.isabs(args[0]):
        sys.exit(__doc__)
    work, only = args[0], args[1:]
    jobs = int(os.environ.get('JOBS', '1'))
    os.makedirs(work, exist_ok=True)
    src = open(os.path.join(HERE, 'fdc1772.v')).read()
    tasks = []                      # (label, kind, fdc path, expect_pass, what)
    if not only and not equiv:
        for kind in ('phys', 'golden'):
            tasks.append(('unmodified_' + kind, kind, os.path.join(HERE, 'fdc1772.v'), True, 'the unmodified fdc1772.v'))
    lines_bad = []
    for name, kind, what, patches in (EQUIVALENT if equiv else MUTANTS):
        if only and name not in only:
            continue
        s = src
        for old, new in patches:
            n = s.count(old)
            if n != 1:
                lines_bad.append('%-18s PATCH DOES NOT APPLY (%d matches)' % (name, n))
                break
            s = s.replace(old, new)
        else:
            p = os.path.join(work, 'fdc1772_%s.v' % name)
            open(p, 'w').write(s)
            tasks.append((name, kind, p, equiv, what))
    for l in lines_bad:
        print(l, flush=True)
    ok_all = not lines_bad

    def one(t):
        label, kind, fdc, expect_pass, what = t
        passed, note, dt = bench(kind, fdc, os.path.join(work, 'run_' + label))
        return t, passed, note, dt

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as ex:
        for (label, kind, fdc, expect_pass, what), passed, note, dt in ex.map(one, tasks):
            if label.startswith('unmodified'):
                verdict = 'PASS' if passed else 'FAIL'
            elif expect_pass:
                verdict = 'SURVIVED' if passed else 'KILLED (not equivalent)'
            else:
                verdict = 'KILLED' if not passed else 'SURVIVED'
            good = passed == expect_pass
            ok_all &= good
            print('%-18s %-6s %-8s (%4.0f s) %s; %s' % (label, kind, verdict, dt, what, note), flush=True)
    print('RESULT: %s' % ('PASS' if ok_all else 'FAIL'))
    sys.exit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
