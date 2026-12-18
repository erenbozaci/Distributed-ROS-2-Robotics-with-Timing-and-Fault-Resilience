"""Deney dosyaları ve senaryo seçimi için ROS gerektirmeyen testler."""
import os
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import run_suite
from run_experiment import Runner, validate_name


@pytest.mark.parametrize('name', ['', '.', '..', '../a', '/tmp/a', r'a\b', 'C:out', 'NUL'])
def test_invalid_name(name):
    with pytest.raises(ValueError):
        validate_name(name)


def test_repeat_preserves_previous_output(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr('os.environ', dict(os.environ))
    previous = tmp_path / 'trial'
    previous.mkdir()
    (previous / 'result').write_text('original')
    runner = Runner({'name': 'trial'}, '.')
    assert Path(runner.params_file).is_absolute()
    assert next(tmp_path.glob('.backups/*/result')).read_text() == 'original'


def test_only_one_experiment(monkeypatch, tmp_path):
    suite = tmp_path / 'suite.yaml'
    suite.write_text(yaml.safe_dump({'experiments': {
        f'E{i}_example': {'runs': [{'name': f'test{i}'}]} for i in (1, 10, 11)
    }}))
    monkeypatch.setattr(run_suite, 'ROOT', str(tmp_path))
    monkeypatch.setattr(sys, 'argv', ['suite', '--suite', str(suite), '--only', 'E1'])
    monkeypatch.setattr(run_suite.time, 'sleep', lambda _: None)
    calls = []
    monkeypatch.setattr(run_suite.subprocess, 'run', lambda cmd, **kw: calls.append((Path(cmd[-1]).name, kw['check'])))
    run_suite.main()
    assert calls == [('E1_example', True)]


def test_missing_raw_data_preserves_summary(tmp_path):
    pytest.importorskip('pandas')
    import r2g_analysis
    summary = tmp_path / 'summary.json'
    summary.write_text('{"mission_success":true}')
    with pytest.raises(FileNotFoundError):
        r2g_analysis.summarize(tmp_path)
    assert summary.read_text() == '{"mission_success":true}'
