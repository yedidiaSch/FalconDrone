# MAVLink C library (v2, common dialect)

Copied unmodified from https://github.com/mavlink/c_library_v2
commit c8ced729211dfb304db1bcdedc3a4dee2a482f3e (2026-11-27): the top-level
helpers plus the `common`, `standard` and `minimal` dialect folders only.
The generated library is MIT licensed (see the upstream repository).

To update: clone c_library_v2 and copy the same files over these, or
regenerate with `mavgen.py --lang=C --wire-protocol=2.0 common.xml`.
