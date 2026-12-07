"""Guard the repository skeleton and tooling configuration against regressions."""

import tomllib
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]

REQUIRED_FILES = (
    'README.md',
    'LICENSE',
    'CONTRIBUTING.md',
    'AGENTS.md',
    'CLAUDE.md',
    '.gitignore',
    'pyproject.toml',
    'requirements.txt',
    'requirements-dev.txt',
    'dependencies.yaml',
    'scripts/setup_dev_environment.sh',
    '.pre-commit-config.yaml',
    '.clang-format',
    '.clang-tidy',
    'ros2_ws/colcon_defaults.yaml',
    'scripts/check.sh',
)

REQUIRED_DIRECTORIES = (
    'docs/architecture',
    'docs/design-decisions',
    'docs/tutorials',
    'research',
    'ros2_ws/src',
    'simulation/models',
    'simulation/worlds',
    'simulation/experiments',
    'memory',
    'benchmarks',
    'tests',
    'scripts',
    'results',
    'videos',
)


@pytest.mark.parametrize('relative_path', REQUIRED_FILES)
def test_required_file_exists(relative_path: str) -> None:
    assert (REPO_ROOT / relative_path).is_file()


@pytest.mark.parametrize('relative_path', REQUIRED_DIRECTORIES)
def test_required_directory_is_tracked(relative_path: str) -> None:
    directory = REPO_ROOT / relative_path
    assert directory.is_dir()
    # Git does not track empty directories; each skeleton directory carries a
    # README.md describing its purpose until real content arrives.
    assert any(directory.iterdir()), f'{relative_path} is empty and would not be committed'


def test_license_is_mit() -> None:
    text = (REPO_ROOT / 'LICENSE').read_text(encoding='utf-8')
    assert text.startswith('MIT License')


def test_python_tooling_targets_ros2_jazzy_python() -> None:
    config = tomllib.loads((REPO_ROOT / 'pyproject.toml').read_text(encoding='utf-8'))
    assert config['tool']['ruff']['target-version'] == 'py312'
    assert config['tool']['mypy']['python_version'] == '3.12'
    assert config['tool']['mypy']['strict'] is True


def test_check_script_is_executable() -> None:
    mode = (REPO_ROOT / 'scripts/check.sh').stat().st_mode
    assert mode & 0o111
