"""验证审核状态、详情弹窗及长报告不会撑大桌面控制台。"""

from concurrent.futures import Future
import os
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QPushButton, QTableWidget, QTextEdit
import pytest

import desktop_console


def make_console():
    table = QTableWidget(0, 10)
    console = desktop_console.Console.__new__(desktop_console.Console)
    console.table = table
    console.audit_pending = {}
    console.audit_results = {}
    console._closing = False
    return console, table


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def window(app, tmp_path, monkeypatch):
    monkeypatch.setattr(desktop_console.Console, "refresh", lambda self: None)
    monkeypatch.setattr(desktop_console.Console, "refresh_list", lambda self: None)
    cameras = SimpleNamespace(topics=[f"/camera_{name}/color/image_raw"
                                     for name in ("wrist_left", "wrist_right", "top")],
                              depth_topics=[None] * 3)
    console = desktop_console.Console({"output_dir": str(tmp_path)}, cameras)
    for timer in (console.frames_timer, console.status_timer, console.list_timer, console.work_timer):
        timer.stop()
    yield console
    console.close()
    app.processEvents()


def test_every_episode_row_has_an_audit_button(app):
    console, table = make_console()
    console.show_episodes([
        {"episode_number": 2, "mode": "skill", "skill": "pick_and_place_banana_in_box",
         "task": "香蕉入盒", "language_instruction": "抓起香蕉", "outcome": "success",
         "recorded_duration_sec": 12.5, "started_at_unix_ns": 1_800_000_000_000_000_000,
         "path": "/tmp/episode_000002"},
        {"episode_number": 1, "path": "/tmp/episode_000001"}])
    assert table.rowCount() == 2
    for row in range(2):
        button = table.cellWidget(row, 8)
        assert isinstance(button, QPushButton)
        assert button.text() == "审核" and button.isEnabled()
        assert table.item(row, 9).text().startswith("/tmp/episode_")
        assert "π0.5" in button.toolTip()


def test_pending_and_verdict_states_are_rendered(app):
    console, table = make_console()
    path = "/tmp/episode_000001"
    console.show_episodes([{"episode_number": 1, "path": path}])
    button = table.cellWidget(0, 8)
    console.audit_pending[path] = object()
    console._refresh_audit_cells()
    assert button.text() == "审核中…" and not button.isEnabled()
    del console.audit_pending[path]
    console.audit_results[path] = {
        "verdict": "partial", "verdict_text": "仅分段可用", "episode_id": "episode_000001",
        "summary": "序列连续性：2 个片段；文件完整性：通过",
        "checks": [{"label": "序列连续性", "status": "warn", "detail": "2 个片段"},
                   {"label": "文件完整性", "status": "pass", "detail": "消息数一致"}],
        "segments": [{"frames": 20, "windows": 5, "usable": True},
                     {"frames": 4, "windows": 0, "usable": False}],
        "note": "只读审核"}
    console._refresh_audit_cells()
    assert button.text() == "审核结果" and button.isEnabled()
    assert "仅分段可用" in button.toolTip()
    details = desktop_console.audit_report_text(console.audit_results[path])
    assert "序列连续性" in details and "不足 16 步" in details and "消息数一致" not in details


def test_failure_report_is_shown(app):
    console, table = make_console()
    path = "/tmp/episode_000009"
    console.show_episodes([{"episode_number": 9, "path": path}])
    console.audit_results[path] = desktop_console.failure_report(path, ValueError("bag 损坏"))
    console._refresh_audit_cells()
    button = table.cellWidget(0, 8)
    assert button.text() == "审核结果"
    assert "不合格" in button.toolTip()
    assert "bag 损坏" in desktop_console.audit_report_text(console.audit_results[path])


def test_source_rates_are_distinct_from_the_training_grid():
    stats = {'top': {'observed_fps': 30.0}, 'left': {'observed_fps': 15.0}}
    text, tooltip = desktop_console.camera_sync_status({'camera_sync_monitor': {
        'status': 'ok', 'checked_samples': 30, 'fps': 10, 'source_header_stats': stats}})
    assert '正常' in text and '网格 10 Hz' in tooltip
    assert '30.00 fps' in tooltip and '15.00 fps' in tooltip
    report = {'verdict_text': '合格', 'checks': [{'key': 'alignment', 'label': '时间对齐',
        'status': 'pass', 'detail': '正常', 'observed': {'camera_header_stats': stats, 'resample_fps': 10}}]}
    detail = desktop_console.audit_report_text(report)
    assert '未发现采集质量异常' in detail
    assert '统一训练网格' not in detail and 'fps' not in detail


def test_camera_sync_warning_remains_visible_after_recovery():
    text, tooltip = desktop_console.camera_sync_status({'camera_sync_monitor': {
        'status': 'warning', 'checked_samples': 100, 'rejected_samples': 3,
        'last_skew_ms': 20.5, 'max_camera_skew_ms': 40}})
    assert '异常 3/100' in text and '20.5 ms' in text
    assert '离线审核' in tooltip


@pytest.mark.parametrize("verdict, verdict_text", [
    ("pass", "合格"), ("partial", "仅分段可用"), ("fail", "不合格")])
def test_long_report_opens_on_click_without_growing_main_window(app, window, verdict, verdict_text):
    path = "/tmp/episode_000009"
    window.show_episodes([{"episode_number": 9, "path": path}])
    window.show()
    app.processEvents()
    original_size = window.size()
    original_minimum = window.minimumSizeHint()
    detail = "相机来源不匹配，需复核序列号与采集配置。" * 500
    report = desktop_console.failure_report(path, ValueError(detail))
    report.update(verdict=verdict, verdict_text=verdict_text)
    future = Future()
    future.set_result(report)
    window.audit_pending[path] = future
    window.poll_audits()
    app.processEvents()
    assert window.size() == original_size
    assert window.minimumSizeHint() == original_minimum
    assert detail not in window.message.text()
    assert app.activeModalWidget() is None

    observed = {}

    def inspect_and_close():
        dialog = app.activeModalWidget()
        if isinstance(dialog, desktop_console.AuditResultDialog):
            details = dialog.findChild(QTextEdit)
            observed.update(text=details.toPlainText(), read_only=details.isReadOnly(),
                            scrollable=details.verticalScrollBar().maximum() > 0,
                            fits_screen=dialog.screen().availableGeometry().contains(dialog.frameGeometry()))
            next(button for button in dialog.findChildren(QPushButton)
                 if button.text() == "关闭").click()

    QTimer.singleShot(0, inspect_and_close)
    window.table.cellWidget(0, 8).click()
    assert detail in observed["text"] and verdict_text in observed["text"]
    assert observed["read_only"] and observed["scrollable"] and observed["fits_screen"]
    assert not window.audit_pending
    assert window.size() == original_size


def test_initial_click_starts_audit_and_retry_is_explicit(app, window, monkeypatch):
    path = "/tmp/episode_000009"
    window.show_episodes([{"episode_number": 9, "path": path}])
    requested = []
    monkeypatch.setattr(window, "start_audit", requested.append)
    button = window.table.cellWidget(0, 8)
    button.click()
    assert requested == [path]
    window.audit_results[path] = desktop_console.failure_report(path, ValueError("bag 损坏"))
    window._refresh_audit_cells()

    def retry():
        dialog = app.activeModalWidget()
        if isinstance(dialog, desktop_console.AuditResultDialog):
            next(button for button in dialog.findChildren(QPushButton)
                 if button.text() == "重新审核").click()

    QTimer.singleShot(0, retry)
    button.click()
    assert requested == [path, path]
