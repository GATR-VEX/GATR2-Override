# GATR2-Override

The robot program for the Override season.

| Folder | What |
|---|---|
| [brain/](brain/) | The PROS project: the program that runs on the V5 Brain |
| [lib/](lib/README.md) | Libraries: [locaGATR](lib/locaGATR/README.md) (pose), [navigatr](lib/navigatr/README.md) (path following) |
| [docs/](docs/field-frame.md) | Field frame: where x, y and heading point, on red and on blue |

`lib/` is the part reused across seasons: next season's repo starts with a
copy of it.

## Libraries

`brain/Makefile` builds two sets in place:

- `lib/` through [lib/lib.mk](lib/README.md): `GATR2_LIBS := locagatr navigatr`
- GATR2-Electronics, cloned next to this repo, through `brain/gatr2_brain.mk`:
  `GATR2_BRAIN_LIBS := locagatr`

```
C:\GATR2-Electronics
C:\GATR2-Override\brain
```

Use relative paths; drive letters break the toolchain include flags.

## Build

The PROS kernel files (`firmware/`, `include/pros/`) are not in git. After a
fresh clone, in `brain/`:

```
pros c apply kernel@4.2.2 --force-apply --no-download
git checkout -- .gitignore
pros make
```

## Contributing

Changes reach `main` only through a PR: threads resolved, `firmware` and
`host` passing, up to date, one code owner approval, merged by the owner. The rules are on
GitHub under Settings, Rules.
