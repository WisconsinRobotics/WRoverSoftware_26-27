from gesture import Gesture
from dataclasses import dataclass
import numpy as np
import time


@dataclass
class GestureEntry:
    """
    Represents an individual gesture observation and its associated timestamp.

    Gesture entries are used to maintain a chronological history of detected
    gestures, allowing for the analysis of temporal consistency.
    """

    def __init__(self, gesture: Gesture):
        """
        Constructs a gesture entry using the current system time.

        Args:
            gesture (Gesture): The gesture associated with this observation.
        """
        self._time_ms = time.time_ns() // 1_000_000
        self._gesture = gesture

    @property
    def time_ms(self):
        """
        Returns the time at which this gesture entry was created, represented
        in milliseconds since the Unix epoch.
        """
        return self._time_ms

    @property
    def gesture(self):
        """
        Returns the gesture associated with this observation.
        """
        return self._gesture


class TemporalGestureContainer:
    """
    Maintains a chronological collection of recently observed gestures.

    This container allows for efficient retrieval of gesture observations
    within a specified time window through binary search. This history can
    be used to evaluate the temporal consistency of gesture detections.

    To limit memory usage, the container periodically attempts to discard
    observations older than five seconds.

    Note:
        The container assumes that entries are appended in chronological
        order and that the system clock does not move backward.
    """

    def __init__(self):
        """
        Initializes an empty gesture history and its associated purge counter.
        """
        self.collection = np.array([])

        # Number of purge requests since the previous purge operation.
        self.purge_count = 0

        # Number of purge requests to skip before performing a purge.
        self.req_purge_count = (
            21  # Every 20 frames it purges. Each purge adds an additional call
        )

    def append(self, gesture: Gesture):
        """
        Appends a timestamped gesture observation to the internal history.

        The timestamp is generated when this method is called, rather than
        when the gesture was originally captured or classified.

        Args:
            gesture (Gesture): The newly observed gesture.
        """
        gesture_entry = GestureEntry(gesture)
        self.collection = np.append(self.collection, np.array(gesture_entry))

    def get_last(self, span_ms: int):
        """
        Retrieves all gesture observations within the specified time window.

        A binary search is used to identify the earliest entry whose
        timestamp is greater than or equal to the beginning of the window.

        Args:
            span_ms (int): Duration of the desired time window, in
                milliseconds, measured backward from the current time.

        Returns:
            np.ndarray | None: A chronological collection of GestureEntry
                objects within the requested time window, or None if no
                matching observations exist.

        Note:
            Historical data is periodically limited to the last 5000 ms.
            Requests exceeding this duration are therefore not guaranteed
            to contain the complete requested history.
        """

        # Periodically discard outdated observations to limit memory usage.
        self.purge_data()

        # Determine the earliest acceptable timestamp for the requested window.
        curr_time = time.time_ns() // 1_000_000

        # Locate the first observation that falls within the time window.
        best_index = self.search_lower_bound(
            curr_time - span_ms, 0, self.collection.size - 1
        )

        if best_index != -1:
            return self.collection[best_index:]

        # No observations fall within the requested time window.
        return None

    def purge_data(self):
        """
        Periodically attempts to remove observations older than five seconds.

        Purging is deferred until the purge counter reaches its configured
        threshold. This avoids performing unnecessary history maintenance
        during every retrieval operation.

        If no recent observations are found, the existing collection is
        currently left unchanged.
        """

        # Defer purging until the configured threshold has been reached.
        if self.purge_count < self.req_purge_count:
            self.purge_count += 1
            return

        # Reset the counter before retrieving the retained observations.
        self.purge_count = 0

        # Retrieve observations recorded within the last five seconds.
        recent_data = self.get_last(5000)

        if recent_data is None:
            self.collection = np.array([], dtype=object)
            return

        # Replace the existing history with the retained observations.
        self.collection = recent_data

    def search_lower_bound(self, time_ms: int, low: int, high: int) -> int:
        """
        Recursively searches for the earliest gesture entry whose timestamp
        is greater than or equal to the specified timestamp.

        Unlike a conventional binary search, this method does not require
        an exact match. Instead, it identifies the lower bound of all
        observations satisfying the timestamp constraint.

        Args:
            time_ms (int): Minimum acceptable timestamp, in milliseconds
                since the Unix epoch.
            low (int): Inclusive lower index of the search interval.
            high (int): Inclusive upper index of the search interval.

        Returns:
            int: Index of the earliest qualifying observation, or -1 if
                no qualifying observation exists in the search interval.

        Time Complexity:
            O(log n), where n is the number of entries being searched.

        Space Complexity:
            O(log n), due to recursive function calls.
        """

        # Base case: The search interval has been exhausted.
        if low > high:
            return -1

        middle = (low + high) // 2
        curr_time = self.collection[middle].time_ms

        # If the middle observation is too old, all preceding observations
        # are also too old. Continue searching the right half.
        if curr_time < time_ms:
            return self.search_lower_bound(time_ms, middle + 1, high)

        # The middle observation satisfies the timestamp constraint.
        # Search the left half for an earlier qualifying observation.
        best_index = self.search_lower_bound(time_ms, low, middle - 1)

        # If no earlier observation qualifies, the middle entry is the
        # earliest valid observation within the current search interval.
        if best_index == -1:
            return middle

        return best_index
