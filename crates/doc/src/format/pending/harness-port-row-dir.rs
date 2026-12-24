//! Harness ports may store an optional `row_dir` direction to orient connector pin rows
//! and housings independently of `pad_normal`. Older designs default to `None` and keep
//! existing `pad_normal` / axis-aligned orientation. The last release opens newer designs
//! with a format warning and preserves unread fields.
