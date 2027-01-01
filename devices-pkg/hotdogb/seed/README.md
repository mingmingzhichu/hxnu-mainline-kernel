# Stage-cache seed input (hotdogb)

`seed-input.tar.xz` holds the `.metallib` files of the Darwin 27 system image -- 62 libraries as they lie on the
system (`System/Library/...`, `System/Cryptexes/OS/System/Library/...`), CoreAnimation's `default.metallib`
among them. The kernel job's seed step of `.github/workflows/build-hotdogb.yml` sweeps them with the host build of the
compiler (`gpu/tools/metal-precompile.py`, `gpu/tools/mk-mesa-host.sh`) into the compiled-stage cache seed, which
the small image carries as `/darwin/share/gpu-cache` (`userland/darwin/userland/root26-darwin.sh`).
