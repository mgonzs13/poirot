# Copyright 2026 Miguel Ángel González Santamarta
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rclpy

from poirot.poirot import Poirot


def test_reset_instance_returns_a_new_object():
    rclpy.init()
    try:
        first = Poirot.get_instance()
        Poirot.reset_instance()
        second = Poirot.get_instance()
        assert first is not second
    finally:
        Poirot.reset_instance()
        rclpy.shutdown()


def test_reset_stops_async_publisher(monkeypatch):
    monkeypatch.setenv("POIROT_PUBLISH_ASYNC", "1")
    rclpy.init()
    try:
        instance = Poirot.get_instance()
        assert instance._publish_thread is not None
        Poirot.reset_instance()
        assert instance._publish_thread is None
    finally:
        Poirot.reset_instance()
        rclpy.shutdown()


def test_async_publisher_drops_when_queue_is_full(monkeypatch):
    import time

    from poirot_msgs.msg import FunctionStats

    monkeypatch.setenv("POIROT_PUBLISH_ASYNC", "1")
    monkeypatch.setenv("POIROT_PUBLISH_QUEUE", "1")
    rclpy.init()
    try:
        profiler = Poirot()
        original_publish = profiler._publisher.publish

        def slow_publish(msg):
            time.sleep(0.1)
            original_publish(msg)

        profiler._publisher.publish = slow_publish
        for _ in range(10):
            profiler._publish_stats(FunctionStats())
        assert profiler.dropped_messages > 0
        profiler.shutdown()
    finally:
        Poirot.reset_instance()
        rclpy.shutdown()
