#!/bin/sh
set -eu

WEBOTS_HOME=${WEBOTS_HOME:?}
WEBOTS_CONTROLLER_LIB_PATH=${WEBOTS_CONTROLLER_LIB_PATH:-"$WEBOTS_HOME/lib/controller"}
WEBOTS_LIB_PATH=${WEBOTS_LIB_PATH:-"$WEBOTS_HOME/lib/webots"}
WEBOTS_CONTROLLER_C_LIB=${WEBOTS_CONTROLLER_C_LIB:-}
WEBOTS_CONTROLLER_CPP_LIB=${WEBOTS_CONTROLLER_CPP_LIB:-}
WEBOTS_CONTROLLER_C_RUNTIME=${WEBOTS_CONTROLLER_C_RUNTIME:-}
WEBOTS_CONTROLLER_CPP_RUNTIME=${WEBOTS_CONTROLLER_CPP_RUNTIME:-}
WEBOTS_QT_VERSION=${WEBOTS_QT_VERSION:-}
WEBOTS_QT_INCLUDE_DIR=${WEBOTS_QT_INCLUDE_DIR:-}
WEBOTS_QT_LIB_DIR=${WEBOTS_QT_LIB_DIR:-}
WEBOTS_QT_LIBRARIES=${WEBOTS_QT_LIBRARIES:-}
WEBOTS_QT_CORE_LIBRARIES=${WEBOTS_QT_CORE_LIBRARIES:-}
WEBOTS_QT_MOC=${WEBOTS_QT_MOC:-}
WEBOTS_CLEAN_DISTRIBUTABLE_TARGETS=${WEBOTS_CLEAN_DISTRIBUTABLE_TARGETS:-}
WEBOTS_SKIP_CROSS_COMPILATION=${WEBOTS_SKIP_CROSS_COMPILATION:-}
WEBOTS_GENERIC_WINDOW_RPATH_REL=${WEBOTS_GENERIC_WINDOW_RPATH_REL:-}

if [ -n "$WEBOTS_CONTROLLER_C_LIB" ] || [ -n "$WEBOTS_CONTROLLER_CPP_LIB" ]; then
  mkdir -p "$WEBOTS_CONTROLLER_LIB_PATH"
fi
if [ -n "$WEBOTS_CONTROLLER_C_LIB" ] && [ -f "$WEBOTS_CONTROLLER_C_LIB" ]; then
  cp -f "$WEBOTS_CONTROLLER_C_LIB" "$WEBOTS_CONTROLLER_LIB_PATH/"
fi
if [ -n "$WEBOTS_CONTROLLER_CPP_LIB" ] && [ -f "$WEBOTS_CONTROLLER_CPP_LIB" ]; then
  cp -f "$WEBOTS_CONTROLLER_CPP_LIB" "$WEBOTS_CONTROLLER_LIB_PATH/"
fi
if [ -n "$WEBOTS_CONTROLLER_C_RUNTIME" ] && [ -f "$WEBOTS_CONTROLLER_C_RUNTIME" ]; then
  cp -f "$WEBOTS_CONTROLLER_C_RUNTIME" "$WEBOTS_CONTROLLER_LIB_PATH/Controller.dll"
fi
if [ -n "$WEBOTS_CONTROLLER_CPP_RUNTIME" ] && [ -f "$WEBOTS_CONTROLLER_CPP_RUNTIME" ]; then
  cp -f "$WEBOTS_CONTROLLER_CPP_RUNTIME" "$WEBOTS_CONTROLLER_LIB_PATH/CppController.dll"
fi

if [ -z "$WEBOTS_QT_VERSION" ]; then
  if command -v moc-qt6 >/dev/null 2>&1; then
    WEBOTS_QT_VERSION=6
  elif command -v moc-qt5 >/dev/null 2>&1; then
    WEBOTS_QT_VERSION=5
  elif command -v moc >/dev/null 2>&1; then
    moc_major=$(moc -v 2>&1 | awk '{print $2}' | cut -d. -f1 || true)
    if [ "$moc_major" = "5" ]; then
      WEBOTS_QT_VERSION=5
    elif [ "$moc_major" = "6" ]; then
      WEBOTS_QT_VERSION=6
    fi
  fi
fi
if [ -z "$WEBOTS_QT_VERSION" ] && command -v pkg-config >/dev/null 2>&1; then
  if pkg-config --exists Qt6Core 2>/dev/null; then
    WEBOTS_QT_VERSION=6
  elif pkg-config --exists Qt5Core 2>/dev/null; then
    WEBOTS_QT_VERSION=5
  fi
fi
if [ -z "$WEBOTS_QT_INCLUDE_DIR" ] && command -v pkg-config >/dev/null 2>&1; then
  if [ "$WEBOTS_QT_VERSION" = "6" ]; then
    WEBOTS_QT_INCLUDE_DIR=$(pkg-config --variable=includedir Qt6Core 2>/dev/null || true)
    WEBOTS_QT_LIB_DIR=$(pkg-config --variable=libdir Qt6Core 2>/dev/null || true)
  elif [ "$WEBOTS_QT_VERSION" = "5" ]; then
    WEBOTS_QT_INCLUDE_DIR=$(pkg-config --variable=includedir Qt5Core 2>/dev/null || true)
    WEBOTS_QT_LIB_DIR=$(pkg-config --variable=libdir Qt5Core 2>/dev/null || true)
  fi
fi
if [ -z "$WEBOTS_QT_INCLUDE_DIR" ]; then
  if [ "$WEBOTS_QT_VERSION" = "5" ] && [ -d /usr/include/qt5 ]; then
    WEBOTS_QT_INCLUDE_DIR=/usr/include/qt5
  elif [ -d /usr/include/qt6 ]; then
    WEBOTS_QT_INCLUDE_DIR=/usr/include/qt6
  elif [ -d /usr/include/qt ]; then
    WEBOTS_QT_INCLUDE_DIR=/usr/include/qt
  fi
fi
if [ -z "$WEBOTS_QT_LIB_DIR" ]; then
  if [ "$WEBOTS_QT_VERSION" = "5" ] && [ -d /usr/lib/qt5 ]; then
    WEBOTS_QT_LIB_DIR=/usr/lib/qt5
  elif [ -d /usr/lib/qt6 ]; then
    WEBOTS_QT_LIB_DIR=/usr/lib/qt6
  elif [ -d /usr/lib64/qt6 ]; then
    WEBOTS_QT_LIB_DIR=/usr/lib64/qt6
  fi
fi
if [ -z "$WEBOTS_QT_LIBRARIES" ]; then
  if [ "$WEBOTS_QT_VERSION" = "5" ]; then
    WEBOTS_QT_LIBRARIES='-lQt5Core -lQt5Gui -lQt5Widgets'
    WEBOTS_QT_CORE_LIBRARIES=${WEBOTS_QT_CORE_LIBRARIES:-'-lQt5Core'}
  else
    WEBOTS_QT_LIBRARIES='-lQt6Core -lQt6Gui -lQt6Widgets'
    WEBOTS_QT_CORE_LIBRARIES=${WEBOTS_QT_CORE_LIBRARIES:-'-lQt6Core'}
  fi
fi
if [ -z "$WEBOTS_QT_MOC" ]; then
  if [ "$WEBOTS_QT_VERSION" = "5" ] && command -v moc-qt5 >/dev/null 2>&1; then
    WEBOTS_QT_MOC=$(command -v moc-qt5)
  elif [ "$WEBOTS_QT_VERSION" = "6" ] && command -v moc-qt6 >/dev/null 2>&1; then
    WEBOTS_QT_MOC=$(command -v moc-qt6)
  elif command -v moc >/dev/null 2>&1; then
    WEBOTS_QT_MOC=$(command -v moc)
  fi
fi

build_makefile() {
  goal=${2:-release}
  # the libraries and header files of this build, never the pkg-config files of an installed Webots
  make -C "$1" "$goal" WEBOTS_HOME="$WEBOTS_HOME" WEBOTS_USE_PKG_CONFIG= \
    WEBOTS_CONTROLLER_LIB_PATH="$WEBOTS_CONTROLLER_LIB_PATH" \
    WEBOTS_LIB_PATH="$WEBOTS_LIB_PATH" \
    ${WEBOTS_SKIP_CROSS_COMPILATION:+WEBOTS_SKIP_CROSS_COMPILATION="$WEBOTS_SKIP_CROSS_COMPILATION"} \
    ${WEBOTS_GENERIC_WINDOW_RPATH_REL:+WEBOTS_GENERIC_WINDOW_RPATH_REL="$WEBOTS_GENERIC_WINDOW_RPATH_REL"} \
    ${WEBOTS_QT_INCLUDE_DIR:+QT_INCLUDE_DIR="$WEBOTS_QT_INCLUDE_DIR"} \
    ${WEBOTS_QT_LIB_DIR:+QT_LIB_DIR="$WEBOTS_QT_LIB_DIR"} \
    ${WEBOTS_QT_LIBRARIES:+QT_LIBRARIES="$WEBOTS_QT_LIBRARIES"} \
    ${WEBOTS_QT_CORE_LIBRARIES:+QT_CORE_LIBRARIES="$WEBOTS_QT_CORE_LIBRARIES"} \
    ${WEBOTS_QT_MOC:+MOC="$WEBOTS_QT_MOC"}
}

# rebuild the folders given as arguments, relative to WEBOTS_HOME, from scratch, so that no binary built for another
# location is installed, or else build every project tree
if [ "$#" -gt 0 ]; then
  for project_dir in "$@"; do
    echo "# building $WEBOTS_HOME/$project_dir"
    build_makefile "$WEBOTS_HOME/$project_dir" clean
    build_makefile "$WEBOTS_HOME/$project_dir"
  done
  exit 0
fi

fail=0
for project_tree in resources/projects projects; do
  if [ -n "$WEBOTS_CLEAN_DISTRIBUTABLE_TARGETS" ]; then
    echo "# cleaning distributable targets in $WEBOTS_HOME/$project_tree"
    if ! build_makefile "$WEBOTS_HOME/$project_tree" clean; then
      echo "# distributable target clean failed in $WEBOTS_HOME/$project_tree" >&2
      fail=1
      continue
    fi
  fi
  echo "# building distributable targets in $WEBOTS_HOME/$project_tree"
  if ! build_makefile "$WEBOTS_HOME/$project_tree"; then
    echo "# distributable target build failed in $WEBOTS_HOME/$project_tree" >&2
    fail=1
  fi
done

if [ "${WEBOTS_CONTROLLERS_STRICT:-0}" = "1" ] && [ "$fail" -ne 0 ]; then
  exit 1
fi
