#!/bin/sh
# Build BabbleSim into $BSIM_OUT_PATH on an x86-64 Linux host: in CI, or in the container with
# tools/docker/run.sh zwave/tools/docker/build_bsim.sh
set -e
c=$BSIM_COMPONENTS_PATH/ext_libCryptov1
out=$BSIM_OUT_PATH/components/ext_libCryptov1

# ext_libCryptov1 configures its OpenSSL with "setarch i386", which emulated x86 hosts refuse;
# configure it for 32-bit Linux directly and leave the rest of its build as it is.
if [ ! -f "$out/libcrypto.a" ]; then
	tmp=$(mktemp -d)
	tar xzf "$c/source-1.0.2g.tar.gz" -C "$tmp"
	(cd "$tmp/source-1.0.2g" &&
	 ./Configure linux-elf -m32 -g -fPIC no-idea no-camellia no-seed no-bf no-cast no-rc2 \
		no-rc4 no-rc5 no-md2 no-md4 no-ripemd no-mdc2 no-dsa no-dh no-ec no-ecdsa no-ecdh \
		no-sock no-ssl2 no-ssl3 no-err no-krb5 no-engine no-hw >/dev/null &&
	 make MAKEFLAGS= depend >/dev/null 2>&1 && make MAKEFLAGS= build_libcrypto >/dev/null 2>&1)
	mkdir -p "$out"
	cp "$tmp/source-1.0.2g/libcrypto.a" "$out/"
	rm -rf "$tmp"
fi

# A workspace from west.yml has the components only; BabbleSim builds from their parent.
[ -e "$BSIM_COMPONENTS_PATH/../Makefile" ] ||
	ln -s components/common/Makefile "$BSIM_COMPONENTS_PATH/../Makefile"
make -C "$BSIM_COMPONENTS_PATH/.." everything -j"$(nproc 2>/dev/null || echo 8)" >/dev/null
ls "$BSIM_OUT_PATH/lib" | grep -i crypto
