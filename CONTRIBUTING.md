# Contributing

Keep each change focused. For bug reports, include the revision, hardware and
OS, the command or steps, expected and actual behavior, and sanitized logs.
Report vulnerabilities through the [security policy](SECURITY.md).

## Local version control

Use Jujutsu for local version control. The repository is colocated with Git,
so the existing Git history, tags, remotes and GitHub tooling still work. To
set up an existing Git clone, run `jj git init --colocate` once.

Review `jj status` and `jj diff` before editing or committing. Jujutsu snapshots
the working copy automatically. Give `jj commit` explicit paths to leave other
work in the working copy.

```sh
jj commit -m "Describe the change" path/to/owned-file
```

Use `CaswellRyder/<topic>` for new bookmarks and branches. Review the revision
before moving a bookmark, and keep published history intact. Use Jujutsu for
local changes and keep pushing an explicit step. Write plain commit and pull
request titles and preserve contributor credit.

## Checks and data

Run the checks in the [README](README.md). Use generated fixtures for tests
and keep credentials, datasets, recordings and intermediate weights out of
Git. Preserve the frozen v1 weights, metadata and hashes. Record the parent
artifacts, class order, preprocessing and validation results for new weights.

Keep the EngDes2 `IMG_` family out of training, calibration and negative
mining. Preserve the separate reserved test. See the [software guide](DOCUMENTATION.md)
for the data split and [third-party notices](THIRD_PARTY_NOTICES.md) for attribution.
