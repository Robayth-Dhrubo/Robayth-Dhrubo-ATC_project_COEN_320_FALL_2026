# QNX header stubs — compile-time check only

These headers declare the **real** QNX Neutrino 7.x signatures for the handful
of services this project uses. They contain declarations only; nothing links
against them and nothing here ever runs.

## Why they exist

The project builds two ways: natively on QNX, and on a host through
`common/qnx_compat.{h,cpp}` for development and demonstration. That creates a
specific hazard — on the host, every call to `MsgSend`, `name_attach`,
`SIGEV_PULSE_INIT` and the rest is type-checked against *our own* shim
declarations. If a shim signature differs from Neutrino's, the host build
compiles happily and the QNX build fails, and the failure is only discovered on
the target.

Compiling the whole project against these stubs with `__QNXNTO__` defined
closes that gap: the QNX code paths are selected, the shim is excluded, and
every call site is checked against the genuine API.

```bash
make qnxcheck
```

## What it does and does not prove

Proves: the QNX code paths are syntactically valid and every QNX call site
matches the real Neutrino signature and argument types.

Does **not** prove: that it links, that it runs, or anything about timing
behaviour. Only a real QNX target shows that. Run it there before relying on
any measurement — see `docs/QNX_SETUP.md`.

## Signature sources

Taken from the QNX SDP 7.x headers (`sys/neutrino.h`, `sys/dispatch.h`,
`sys/syspage.h`). If a future SDP changes one, the stub must be updated to
match — a stub that disagrees with the real header is worse than no stub.
