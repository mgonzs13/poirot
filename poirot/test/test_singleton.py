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
