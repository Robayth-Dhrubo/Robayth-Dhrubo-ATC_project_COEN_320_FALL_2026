#!/usr/bin/env python3
"""
Validate the QNX Momentics .cproject files.

These files are XML that Eclipse CDT reads but never checks for us: a wrong
cross-reference does not raise an error, it silently produces a project that
imports but will not build, and that is only discovered on the target machine.
This checker asserts the invariants that matter, and is wired into
scripts/run_tests.sh so an edit cannot quietly break them.

Checked, per project:
  - the document is well-formed XML
  - every build configuration has its own toolchain
  - scanner discovery is keyed by CONFIGURATION id (CDT's actual convention,
    confirmed against the lab template) and covers every configuration
  - each configuration's CPU option agrees with its name, so x86_64-debug
    really does build for x86_64
  - both architectures required by the course are present: aarch64le for the
    lab's Raspberry Pi targets, x86_64 for the virtual machines the project
    description names
  - no id is duplicated beyond the class-reference ids the template itself
    repeats once per configuration
"""
import collections
import os
import re
import sys
import xml.dom.minidom

PROJECTS = ['Lab4_ATC', 'ATC_Computer', 'Display']
NEEDED_CPUS = ('aarch64le', 'x86_64')

def check(project):
    path = os.path.join(project, '.cproject')
    problems = []
    s = open(path).read()

    try:
        xml.dom.minidom.parseString(s)
    except Exception as exc:
        return ['%s: malformed XML: %s' % (path, exc)]

    cfgs = re.findall(r'<cconfiguration id="([^"]+)"', s)
    tcs  = re.findall(r'<toolChain\b[^>]*\bid="([^"]+)"', s)
    scan = re.findall(r'scannerConfigBuildInfo instanceId="([^"]+)"', s)
    names = re.findall(r'<storageModule[^>]*name="((?:aarch64le|x86_64)-\w+)"', s)

    if len(cfgs) != len(tcs):
        problems.append('%s: %d configurations but %d toolchains'
                        % (path, len(cfgs), len(tcs)))
    if len(set(tcs)) != len(tcs):
        problems.append('%s: toolchain ids are not unique' % path)
    if set(scan) != set(cfgs):
        missing = set(cfgs) - set(scan)
        orphan  = set(scan) - set(cfgs)
        if missing:
            problems.append('%s: no scanner discovery for %s' % (path, sorted(missing)))
        if orphan:
            problems.append('%s: scanner entries for unknown configs %s' % (path, sorted(orphan)))

    for block in re.findall(r'<cconfiguration.*?</cconfiguration>', s, re.S):
        nm  = re.search(r'name="((?:aarch64le|x86_64)-\w+)"', block)
        cpu = re.search(r'com\.qnx\.qcc\.option\.gen\.cpu\.(\w+)', block)
        if not nm or not cpu:
            continue
        want = 'aarch64le' if nm.group(1).startswith('aarch64') else 'x86_64'
        if cpu.group(1) != want:
            problems.append('%s: configuration %s compiles for %s'
                            % (path, nm.group(1), cpu.group(1)))

    for cpu in NEEDED_CPUS:
        if not any(n.startswith(cpu) for n in names):
            problems.append('%s: no %s build configuration' % (path, cpu))

    # The template repeats class-reference ids (error parsers, binary parsers)
    # once per configuration, and a configuration id legitimately appears three
    # times. Anything beyond that pattern is a real collision.
    ids = re.findall(r'\bid="([^"]+)"', s)
    counts = collections.Counter(ids)
    ncfg = len(cfgs)
    for key, n in counts.items():
        if n == 1:
            continue
        if key in cfgs and n <= 3:
            continue                      # cconfiguration + storageModule + configuration
        if not re.search(r'\.\d{6,}$', key) and n <= ncfg:
            continue                      # shared class reference, one per config
        problems.append('%s: id %s appears %d times' % (path, key, n))

    if not problems:
        print('  %-14s OK  %d configurations: %s'
              % (project, len(names), ', '.join(sorted(names))))
    return problems

def main():
    print('validating Momentics project files...')
    allp = []
    for p in PROJECTS:
        allp += check(p)
    if allp:
        print()
        for p in allp:
            print('  FAIL: %s' % p)
        return 1
    print('all .cproject files valid for aarch64le and x86_64')
    return 0

if __name__ == '__main__':
    sys.exit(main())
