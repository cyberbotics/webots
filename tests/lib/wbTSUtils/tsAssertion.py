import math
import numbers
from typing import Optional, TypeVar
import sys

from . import tsUtils
from .typeGuardSupport import TypeGuard

T = TypeVar('T')

def _isNanSafe(x, /):
    return isinstance(x, float) and math.isnan(x)


def _isValueInDelta(value, expected, delta):
    if not isinstance(expected, numbers.Number):
        return value == expected

    if _isNanSafe(expected):
        return _isNanSafe(value)

    return abs(value - expected) <= delta


class TestSuiteRobot(tsUtils.TSUtils):
    def assertTrue(self, correct, errorMsg):
        if not correct:
            self.sendErrorAndExit(errorMsg)

    def assertFalse(self, correct, errorMsg):
        if correct:
            self.sendErrorAndExit(errorMsg)

    def assertIsNone(self, value: Optional[T], errorMsg) -> TypeGuard[None]:
        if value is not None:
            self.sendErrorAndExit(errorMsg)

        # Type-hinting: If this function returns, value is None
        return True

    def assertIsNotNone(self, value: Optional[T], errorMsg) -> TypeGuard[T]:
        if value is None:
            self.sendErrorAndExit(errorMsg)

        # Type-hinting: If this function returns, value is not None
        return True

    def assertTypeIs(self, value, expectedType: type[T], errorMsg) -> TypeGuard[T]:
        if not isinstance(value, expectedType):
            self.sendErrorAndExit(errorMsg)

        # Type-hinting: If this function returns, value is T
        return True

    def assertEqual(self, value, expected, errorMsg):
        if not _isValueInDelta(value, expected, 0):
            self.sendErrorAndExit(errorMsg)

    def assertNotEqual(self, value, notExpected, errorMsg):
        if _isValueInDelta(value, notExpected, 0):
            self.sendErrorAndExit(errorMsg)

    def assertInDelta(self, value, expected, delta, errorMsg):
        if not _isValueInDelta(value, expected, delta):
            self.sendErrorAndExit(errorMsg)

    def assertOutDelta(self, value, notExpected, delta, errorMsg):
        if _isValueInDelta(value, notExpected, delta):
            self.sendErrorAndExit(errorMsg)

    def assertValuesInDelta(self, values, expected, delta, errorMsg):
        for (value, expectedValue) in zip(values, expected):
            self.assertInDelta(value, expectedValue, delta, errorMsg)

    def assertValuesOutDelta(self, values, notExpected, delta, errorMsg):
        for (value, notExpectedValue) in zip(values, notExpected):
            self.assertOutDelta(value, notExpectedValue, delta, errorMsg)

    def assertIsBigger(self, value, comparedValue, errorMsg):
        if value <= comparedValue:
            self.sendErrorAndExit(errorMsg)

    def assertRotationEquals(self, rotA, rotB, tol, errorMsg):
        # See ts_assertion.h
        angleA = math.remainder(rotA[3], 2*math.pi)
        angleB = math.remainder(rotB[3], 2*math.pi)

        if abs(angleA - angleB) < tol:
            if abs(angleA) < tol:
                return
            self.assertValuesInDelta(rotA[:3], rotB[:3], tol, errorMsg)
        elif abs(angleA + angleB) < tol:
            if abs(angleA) < tol:
                return
            self.assertValuesInDelta(rotA[:3], [-1 * i for i in rotB[:3]], tol, errorMsg)
        else:
            self.sendErrorAndExit(errorMsg)

    def assertContains(self, haystack, needle, errorMsg):
        if needle not in haystack:
            self.sendErrorAndExit(errorMsg)
