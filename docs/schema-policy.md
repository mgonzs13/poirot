# Schema Compatibility Policy

POIROT has two versioned surfaces: the ROS 2 `ProfilingData` message and the
recorder CSV.

## ProfilingData

`ProfilingData.SCHEMA_VERSION` is the compatibility marker. Bump it when a field
is removed, renamed, has its units changed, or changes meaning. Adding a field
is backward compatible and does not require a bump; consumers must tolerate
unknown fields and default values.

Consumers should reject a message whose `schema_version` is newer than the
version they understand, or at least mark the record as unsupported.

## Recorder CSV

`schema_version` is the first CSV column. The current value is `1`.

- Append new columns at the end where possible.
- Bump the version when a column is removed, reordered, renamed, or changes
  units.
- Consumers must select columns by name, not by position.
- `max_file_bytes` rotation produces numbered files (`.1`, `.2`, ...); each file
  repeats the header and schema version.

## Current policy

The project is pre-1.0. A schema bump may be introduced without a deprecation
window, but it must be recorded in this document and in the release note.
