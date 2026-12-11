# Copyright 1996-2026 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Included by resources/Makefile.include: compilation and link flags, including the Webots controller and ODE libraries.

###-----------------------------------------------------------------------------
### Compilation flags
###-----------------------------------------------------------------------------

# global flags
INCLUDE += -I.
WBCFLAGS += -Wall

# goal dependent flags
ifeq ($(GOAL),debug)
 WBCFLAGS += -ggdb
endif

ifeq ($(TREAT_WARNINGS_AS_ERRORS),1)
CFLAGS += -Werror
endif

ifeq ($(GOAL),release)
 # -O3 has the advantage also to prevents a false positive trojan alert from avast and Kapersky antivirus
 WBCFLAGS += -O3 -DNDEBUG
 ifneq ($(OSTYPE),darwin)
  DYNAMIC_LINK_FLAGS += -s
 endif
endif

ifeq ($(GOAL),profile)
 WBCFLAGS += -pg
 ifneq ($(OSTYPE),darwin)
  ifndef BUILD_STATIC_LIBRARY
   LFLAGS += -pg
  endif
 endif
endif

# platform dependent flags
ifeq ($(OSTYPE),windows)
 WBCFLAGS += -mwindows -Wl,-subsystem,windows -D_GLIBCXX_USE_CXX11_ABI=1
endif

ifeq ($(OSTYPE),linux)
 DYNAMIC_LIBRARIES += -lm
endif

ifeq ($(OSTYPE),darwin)
ifdef NO_FAT_BINARY
 WBCFLAGS += -target $(PROCESSOR)-apple-macos12
 DYNAMIC_LINK_FLAGS += -target $(PROCESSOR)-apple-macos12
endif
 WBCFLAGS += -mmacosx-version-min=$(MACOSX_MIN_SDK_VERSION)
 DYNAMIC_LINK_FLAGS += -mmacosx-version-min=$(MACOSX_MIN_SDK_VERSION)
endif

# location of the Webots headers, which can be overridden by the caller
ifeq ($(OSTYPE),darwin)
 WEBOTS_INCLUDE_PATH = $(WEBOTS_HOME)/Contents/include
else
 WEBOTS_INCLUDE_PATH = $(WEBOTS_HOME)/include
endif
WEBOTS_CONTROLLER_C_INCLUDE_PATH ?= $(WEBOTS_INCLUDE_PATH)/controller/c
WEBOTS_CONTROLLER_CPP_INCLUDE_PATH ?= $(WEBOTS_INCLUDE_PATH)/controller/cpp
WEBOTS_ODE_INCLUDE_PATH ?= $(WEBOTS_INCLUDE_PATH)

# On Linux, an installed Webots provides pkg-config files in <prefix>/<libdir>/pkgconfig, while WEBOTS_HOME is
# <prefix>/share/webots: search there after the caller's PKG_CONFIG_PATH. They are used only when WEBOTS_HOME has no
# controller or ODE library of its own, or when the library path is overridden, so that an installed Webots is never
# used instead of the one in WEBOTS_HOME. The path is passed to every $(shell) call explicitly because GNU Make
# before 4.4 does not export variables to it.
WEBOTS_USE_CONTROLLER_PKG_CONFIG := false
WEBOTS_USE_ODE_PKG_CONFIG := false
ifeq ($(OSTYPE),linux)
 WEBOTS_PKG_CONFIG_DIRS := $(wildcard $(WEBOTS_HOME)/../../lib/pkgconfig $(WEBOTS_HOME)/../../lib64/pkgconfig \
                                      $(WEBOTS_HOME)/../../lib/*/pkgconfig)
 WEBOTS_PKG_CONFIG_PATH := $(subst $(space),:,$(strip $(subst :, ,$(PKG_CONFIG_PATH)) $(WEBOTS_PKG_CONFIG_DIRS)))
 WEBOTS_PKG_CONFIG ?= pkg-config
 webots_pkg_config = PKG_CONFIG_PATH="$(WEBOTS_PKG_CONFIG_PATH)" $(WEBOTS_PKG_CONFIG)
 webots_pkg_config_exists = $(shell $(webots_pkg_config) --exists $(1) >/dev/null 2>&1 && echo true)
 webots_pkg_config_cflags = $(shell $(webots_pkg_config) --cflags $(1) 2>/dev/null)
 webots_pkg_config_libs = $(shell $(webots_pkg_config) --libs $(1) 2>/dev/null)
 ifeq ($(wildcard $(WEBOTS_HOME)/lib/controller/libController.so),)
  WEBOTS_USE_CONTROLLER_PKG_CONFIG := true
 else ifneq ($(WEBOTS_CONTROLLER_LIB_PATH),$(WEBOTS_HOME)/lib/controller)
  WEBOTS_USE_CONTROLLER_PKG_CONFIG := true
 endif
 ifeq ($(wildcard $(WEBOTS_HOME)/lib/webots/libode.so),)
  WEBOTS_USE_ODE_PKG_CONFIG := true
 else ifneq ($(WEBOTS_LIB_PATH),$(WEBOTS_HOME)/lib/webots)
  WEBOTS_USE_ODE_PKG_CONFIG := true
 endif
 ifeq ($(WEBOTS_USE_CONTROLLER_PKG_CONFIG)-$(call webots_pkg_config_exists,webots-controller),true-true)
  WEBOTS_CONTROLLER_PKG_CONFIG = webots-controller
 endif
 ifeq ($(WEBOTS_USE_CONTROLLER_PKG_CONFIG)-$(call webots_pkg_config_exists,webots-cpp-controller),true-true)
  WEBOTS_CPP_CONTROLLER_PKG_CONFIG = webots-cpp-controller
 endif
 ifeq ($(WEBOTS_USE_ODE_PKG_CONFIG)-$(call webots_pkg_config_exists,webots-ode),true-true)
  WEBOTS_ODE_PKG_CONFIG = webots-ode
 endif
endif

ifdef USE_CXX
 ifdef BUILD_STATIC_LIBRARY
  LINKER = ar
 else
  LINKER = $(CXX)
 endif
 ifndef EXCLUDE_CONTROLLERS
  ifdef WEBOTS_CONTROLLER_PKG_CONFIG
   INCLUDE += $(call webots_pkg_config_cflags,$(WEBOTS_CONTROLLER_PKG_CONFIG))
   # libraries such as the vehicle ones are built next to the controller libraries
   DYNAMIC_LIBRARIES += $(call webots_pkg_config_libs,$(WEBOTS_CONTROLLER_PKG_CONFIG)) -L"$(WEBOTS_CONTROLLER_LIB_PATH)"
  else
   DYNAMIC_LIBRARIES += -L"$(WEBOTS_CONTROLLER_LIB_PATH)" -lController
  endif
  ifdef USE_C_API
   INCLUDE += -I"$(WEBOTS_CONTROLLER_C_INCLUDE_PATH)"
  else ifdef WEBOTS_CPP_CONTROLLER_PKG_CONFIG
   INCLUDE += $(call webots_pkg_config_cflags,$(WEBOTS_CPP_CONTROLLER_PKG_CONFIG))
   DYNAMIC_LIBRARIES += $(call webots_pkg_config_libs,$(WEBOTS_CPP_CONTROLLER_PKG_CONFIG))
  else
   DYNAMIC_LIBRARIES += -lCppController
   INCLUDE += -I"$(WEBOTS_CONTROLLER_CPP_INCLUDE_PATH)"
  endif
  ifeq ($(OSTYPE),windows)
   DYNAMIC_LINK_FLAGS += -Wl,--enable-auto-import
  endif
 endif
 ifeq ($(OSTYPE),darwin)
  WBCXXFLAGS += -stdlib=libc++
  DYNAMIC_LINK_FLAGS += -stdlib=libc++
 endif
else
 ifdef BUILD_STATIC_LIBRARY
  LINKER = ar
 else
  LINKER = $(CC)
 endif
 ifndef EXCLUDE_CONTROLLERS
  ifdef WEBOTS_CONTROLLER_PKG_CONFIG
   INCLUDE += $(call webots_pkg_config_cflags,$(WEBOTS_CONTROLLER_PKG_CONFIG))
   # libraries such as the vehicle ones are built next to the controller libraries
   DYNAMIC_LIBRARIES += $(call webots_pkg_config_libs,$(WEBOTS_CONTROLLER_PKG_CONFIG)) -L"$(WEBOTS_CONTROLLER_LIB_PATH)"
  else
   INCLUDE += -I"$(WEBOTS_CONTROLLER_C_INCLUDE_PATH)"
   DYNAMIC_LIBRARIES += -L"$(WEBOTS_CONTROLLER_LIB_PATH)" -lController
  endif
 endif
endif

ifdef BUILD_SHARED_LIBRARY
 DYNAMIC_LINK_FLAGS += -shared
 ifeq ($(OSTYPE),linux)
  WBCFLAGS += -fPIC
 endif
 ifeq ($(OSTYPE),darwin)
  DYNAMIC_LINK_FLAGS += -dynamiclib -compatibility_version 1.0 -current_version 1.0.0
 endif
endif

ifdef BUILD_STATIC_LIBRARY
 ifeq ($(OSTYPE),linux)
  WBCFLAGS += -fPIC
 endif
 STATIC_LINK_FLAGS += rvs
endif

ifeq ($(OSTYPE),darwin)
 ifdef WEBOTS_LIBRARY
  INSTALL_NAME ?= @rpath/Contents/lib/controller/$(MAIN_TARGET)
  LFLAGS += -Xlinker -rpath -Xlinker @loader_path/.. -install_name $(INSTALL_NAME)
 else
  CALLING_MAKEFILE_DIR := $(shell dirname "$(realpath $(firstword $(MAKEFILE_LIST)))")
  WEBOTS_RELATIVE_PATH = $(call computeRelativePath,"$(WEBOTS_HOME_PATH)","$(CALLING_MAKEFILE_DIR)")
  ifneq (,$(findstring ..,$(WEBOTS_RELATIVE_PATH)))
   ifeq ($(TREAT_WARNINGS_AS_ERRORS),1) # this variable is set only if we do a "make distrib"
    DYNAMIC_LINK_FLAGS += -Xlinker -rpath -Xlinker @loader_path/$(WEBOTS_RELATIVE_PATH)../ # add an additional ../ for the Contents folder
   else
    DYNAMIC_LINK_FLAGS += -Xlinker -rpath -Xlinker @loader_path/$(WEBOTS_RELATIVE_PATH)
   endif
   ifdef BUILD_SHARED_LIBRARY
    INSTALL_NAME ?= @rpath$(subst $(WEBOTS_HOME_PATH),,$(CALLING_MAKEFILE_DIR))/$(MAIN_TARGET)
    DYNAMIC_LINK_FLAGS += -install_name $(INSTALL_NAME)
   endif
  endif
 endif
endif


###-----------------------------------------------------------------------------
### ODE
###-----------------------------------------------------------------------------

ifdef USE_ODE
 ifdef WEBOTS_ODE_PKG_CONFIG
  DYNAMIC_LIBRARIES += $(call webots_pkg_config_libs,$(WEBOTS_ODE_PKG_CONFIG))
 else
  DYNAMIC_LIBRARIES += -L"$(WEBOTS_LIB_PATH)" -lode
 endif
 ifeq ($(GOAL),profile)
  DYNAMIC_LIBRARIES += -lstdc++
 endif
 ifeq ($(OSTYPE),darwin)
  DYNAMIC_LINK_FLAGS += -flat_namespace -undefined suppress
  DYNAMIC_LIBRARIES += "$(WEBOTS_HOME)/Contents/Resources/projects/plugins/physics/physics.a"
 else
  DYNAMIC_LIBRARIES += "$(WEBOTS_HOME)/resources/projects/plugins/physics/physics.o"
 endif
 ifdef WEBOTS_ODE_PKG_CONFIG
  INCLUDE += $(call webots_pkg_config_cflags,$(WEBOTS_ODE_PKG_CONFIG))
 else
  INCLUDE += -I"$(WEBOTS_ODE_INCLUDE_PATH)/ode" -I"$(WEBOTS_ODE_INCLUDE_PATH)"
 endif
endif
