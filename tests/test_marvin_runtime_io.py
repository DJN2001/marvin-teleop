"""Slow/broken sinks must not stall the caller that sends robot commands."""
from io import StringIO
import json
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

from marvin_arm.runtime_io import RuntimeOutput


class BlockingTerminal(StringIO):
    def __init__(self):
        super().__init__()
        self.entered, self.release = Event(), Event()

    def write(self, text):
        self.entered.set()
        if not self.release.wait(2):
            raise TimeoutError('test did not release terminal')
        return super().write(text)


class RuntimeOutputTests(unittest.TestCase):
    def test_slow_terminal_does_not_block_or_grow_queue_without_bound(self):
        terminal = BlockingTerminal()
        output = RuntimeOutput(queue_items=2, terminal=terminal)
        try:
            output.message('blocks only worker')
            self.assertTrue(terminal.entered.wait(1))
            self.assertTrue(output.message('queued 1'))
            self.assertTrue(output.message('queued 2'))
            self.assertFalse(output.message('queue full'))
            self.assertEqual(output.dropped_messages, 1)
            self.assertEqual(output.queue.qsize(), 2)
        finally:
            terminal.release.set()
            errors = output.close()
        self.assertEqual(len(errors), 1)
        self.assertIn('1 条', errors[0])
        self.assertIn('queued 2', terminal.getvalue())

    def test_slow_trace_does_not_block_control_and_reports_missing_rows(self):
        sink = BlockingTerminal()
        terminal = StringIO()
        # Keep the in-memory sink available for inspection after writer close.
        sink.close = lambda: None
        with patch.object(Path, 'open', return_value=sink):
            output = RuntimeOutput('reserved.jsonl', queue_items=1, terminal=terminal)
        try:
            output.record({'frame': 1})
            self.assertTrue(sink.entered.wait(1))
            self.assertTrue(output.record({'frame': 2}))
            self.assertFalse(output.record({'frame': 3}))
        finally:
            sink.release.set()
            errors = output.close()
        self.assertEqual([json.loads(line)['frame'] for line in sink.getvalue().splitlines()], [1, 2])
        self.assertTrue(any('缺少 1 帧' in error for error in errors))

    def test_trace_drained_and_existing_file_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'trace.jsonl'
            output = RuntimeOutput(path, terminal=StringIO())
            for index in range(50):
                output.record({'frame': index})
            self.assertEqual(output.close(), [])
            self.assertEqual([json.loads(line)['frame'] for line in path.read_text().splitlines()], list(range(50)))
            original = path.read_bytes()
            with self.assertRaises(FileExistsError):
                RuntimeOutput(path)
            self.assertEqual(path.read_bytes(), original)

    def test_disk_failure_reported_without_losing_terminal_messages(self):
        sink = StringIO()
        def fail(text):
            raise OSError('disk full')
        sink.write = fail
        terminal = StringIO()
        with patch.object(Path, 'open', return_value=sink):
            output = RuntimeOutput('reserved.jsonl', terminal=terminal)
        output.record({'frame': 1})
        output.message('state message still visible')
        errors = output.close()
        self.assertTrue(any('disk full' in error for error in errors))
        self.assertIn('state message still visible', terminal.getvalue())


if __name__ == '__main__':
    unittest.main()
