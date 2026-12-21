# Contributing

## Commit convention

We use [Conventional Commits](https://www.conventionalcommits.org/). Commit messages should be written in English only.

```
type(scope): short description
```

| Type | When to use | Example |
|---|---|---|
| `feat` | new feature | `feat(authentication): add password reset` |
| `fix` | fixing a bug | `fix(parser): handle empty input` |
| `build` | build system | `build(dependencies): update test framework` |
| `chore` | maintenance | `chore: update gitignore` |
| `wip` | unfinished work, (on your own branch only!) | `wip(interface): draft settings page` |
| `docs` | documentation only | `docs(readme): describe build steps` |
| `test` | adding or fixing tests | `test(common): add ring buffer tests` |
| `style` | formatting only, no logic change | `style: format C files with clang-format` |
| `ci` | CI configuration | `ci: add build, test and format workflow` |
| `refactor` | code change without a fix or feature | `refactor(link): split frame parser` |

**Scope** is the module or part of the project affected by the change.
Mark breaking changes with `!` and explain them in the commit body
