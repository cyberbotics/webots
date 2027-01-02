import typing
import sys

# Support using TypeGuard, which was introduced in Python 3.10
# Once we upgrade to Python 3.13, this should probably be switched to TypeIs
if sys.version_info >= (3, 10):
    TypeGuard = typing.TypeGuard
else:
    # If it doesn't exist, just define it to be a specializable boolean
    # This doesn't have much semantic meaning, but it effectively acts
    # as a no-op on versions without a specific type guard
    T = typing.TypeVar('T')
    TypeGuard = typing.Union[bool, T]
