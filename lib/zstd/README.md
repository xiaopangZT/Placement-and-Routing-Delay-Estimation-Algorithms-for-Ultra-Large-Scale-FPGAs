# Vendored Zstandard

Upstream: https://github.com/facebook/zstd, release v1.5.6
(`zstd-1.5.6.tar.gz`, SHA-256
`8c29e06cf42aacc1eafc4077ae2ec6c6fcb96a626157e0593d5e82a34fd403c1`).

Only `lib/zstd.h`, `lib/zstd_errors.h`, `lib/common/`, `lib/compress/`, and
the C sources of `lib/decompress/` are copied, unmodified. The x86-64
assembly Huffman decoder is omitted; CMake builds with `ZSTD_DISABLE_ASM`.

Used under the BSD license in `LICENSE`. The production `estimate` links only
the decompressor; the offline table builder also links the compressor.
