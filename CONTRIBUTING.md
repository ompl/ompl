# Contributing to OMPL

## pre-commit
This repository uses [`pre-commit`](https://pre-commit.com/#install). Follow the `pre-commit` guide to install it locally and then install all git hook scripts
```sh
pre-commit install
```

## Format
OMPL uses the format rules defined by `.clang-format` for C++ files and `ruff format` for Python files. They are enforced automatically by `pre-commit` when you commit. To format all files without committing:
```sh
pre-commit run --all-files
```

## Use of AI tools
There are no limits to the amount of machine generated content in contributions. The following apply to pull requests:

- AI tools should not be credited as authors or co-authors of commits
- Contributors should understand their contribution and be responsible for it during the review process. This includes being able to respond to reviewer comments and patch their submitted code appropriately
- Pull request descriptions and discussion should not consist mostly of machine-generated content

Contributions that do not follow the rules above may be rejected without consideration. Furthermore, the following practices are recommended when using AI tools:

- Especially for large changes, it is highly encouraged that the use of AI tools is transparent and explicitly described
- Use of AI tools for documentation is discouraged
