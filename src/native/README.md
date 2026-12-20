# Shared native services

`src/native/` contains shared native specifications (such as recording) that
span multiple functional domains; native runtime implementations live in
pure-Rust crates under `src/kernels/`.

| Path | Owns |
| --- | --- |
| `recording/` | Native recording and replay specification. |

Domain algorithms stay under their owning `src/<domain>/` tree. Portable
Rust/C ABI compute stays under `src/kernels/`. Product selection and lifecycle
stay under `config/system/products/` and `src/lingtu/`.
