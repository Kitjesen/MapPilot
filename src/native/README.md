# Shared native services

`src/native/` contains C++ support shared by multiple functional domains when
it is neither a portable compute kernel nor owned by one domain package.

| Path | Owns |
| --- | --- |
| `recording/` | Native recording and replay specification. |

Domain algorithms stay under their owning `src/<domain>/` tree. Portable
Rust/C ABI compute stays under `src/kernels/`. Product selection and lifecycle
stay under `config/system/products/` and `src/lingtu/`.
