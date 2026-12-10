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

# A Webots installed by the CMake build, which is not officially supported, keeps its controller and ODE libraries and
# header files out of WEBOTS_HOME, which is <prefix>/share/webots, and describes them in pkg-config files in
# <prefix>/<libdir>/pkgconfig. Setting WEBOTS_USE_PKG_CONFIG to 1 takes all of them from the pkg-config files of the
# installation of WEBOTS_HOME, or, when WEBOTS_HOME is not installed, as in the build folder of the CMake build, from
# the pkg-config files found in PKG_CONFIG_PATH. Otherwise, the libraries and header files of WEBOTS_HOME are used.
ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
 WEBOTS_PKG_CONFIG_DIRS := $(patsubst %/,%,$(dir $(wildcard $(addprefix $(subst \,/,$(WEBOTS_HOME))/../../, \
                             lib/pkgconfig/webots-controller.pc lib64/pkgconfig/webots-controller.pc \
                             lib/*/pkgconfig/webots-controller.pc))))
 ifeq ($(WEBOTS_PKG_CONFIG_DIRS),)
  WEBOTS_PKG_CONFIG := pkg-config
 else ifeq ($(OSTYPE),windows)
  WEBOTS_PKG_CONFIG := PKG_CONFIG_PATH="$(subst $(space),;,$(WEBOTS_PKG_CONFIG_DIRS))" pkg-config
 else
  WEBOTS_PKG_CONFIG := PKG_CONFIG_PATH="$(subst $(space),:,$(WEBOTS_PKG_CONFIG_DIRS))" pkg-config
 endif
 webots_pkg_config = $(or $(shell $(WEBOTS_PKG_CONFIG) $(1) 2>/dev/null),$(error pkg-config did not find $(lastword $(1)).pc))
 WEBOTS_CONTROLLER_PACKAGE := webots-controller
 ifdef USE_CXX
  ifndef USE_C_API
   WEBOTS_CONTROLLER_PACKAGE := webots-cpp-controller
  endif
 endif
endif

ifdef USE_CXX
 ifdef BUILD_STATIC_LIBRARY
  LINKER = ar
 else
  LINKER = $(CXX)
 endif
 ifndef EXCLUDE_CONTROLLERS
  ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
   INCLUDE += $(call webots_pkg_config,--cflags $(WEBOTS_CONTROLLER_PACKAGE))
   DYNAMIC_LIBRARIES += $(call webots_pkg_config,--libs $(WEBOTS_CONTROLLER_PACKAGE))
  else
   DYNAMIC_LIBRARIES += -L"$(WEBOTS_CONTROLLER_LIB_PATH)" -lController
   ifdef USE_C_API
    ifeq ($(OSTYPE),darwin)
     INCLUDE += -I"$(WEBOTS_HOME)/Contents/include/controller/c"
    else
     INCLUDE += -I"$(WEBOTS_HOME)/include/controller/c"
    endif
   else
    DYNAMIC_LIBRARIES += -lCppController
    ifeq ($(OSTYPE),darwin)
     INCLUDE += -I"$(WEBOTS_HOME)/Contents/include/controller/cpp"
    else
     INCLUDE += -I"$(WEBOTS_HOME)/include/controller/cpp"
    endif
   endif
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
  ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
   INCLUDE += $(call webots_pkg_config,--cflags $(WEBOTS_CONTROLLER_PACKAGE))
   DYNAMIC_LIBRARIES += $(call webots_pkg_config,--libs $(WEBOTS_CONTROLLER_PACKAGE))
  else
   ifeq ($(OSTYPE),darwin)
    INCLUDE += -I"$(WEBOTS_HOME)/Contents/include/controller/c"
   else
    INCLUDE += -I"$(WEBOTS_HOME)/include/controller/c"
   endif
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
 ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
  DYNAMIC_LIBRARIES += $(call webots_pkg_config,--libs webots-ode)
 else
  DYNAMIC_LIBRARIES += -L"$(WEBOTS_LIB_PATH)" -lode
 endif
 ifeq ($(GOAL),profile)
  DYNAMIC_LIBRARIES += -lstdc++
 endif
 ifeq ($(OSTYPE),darwin)
  DYNAMIC_LINK_FLAGS += -flat_namespace -undefined suppress
  DYNAMIC_LIBRARIES += "$(WEBOTS_HOME)/Contents/Resources/projects/plugins/physics/physics.a"
  ifneq ($(WEBOTS_USE_PKG_CONFIG),1)
   INCLUDE += -I"$(WEBOTS_HOME)/Contents/include/ode" -I"$(WEBOTS_HOME)/Contents/include"
  endif
 else
  ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
   DYNAMIC_LIBRARIES += "$(call webots_pkg_config,--variable=physics_object webots-ode)"
  else
   DYNAMIC_LIBRARIES += "$(WEBOTS_HOME)/resources/projects/plugins/physics/physics.o"
   INCLUDE += -I"$(WEBOTS_HOME)/include/ode" -I"$(WEBOTS_HOME)/include"
  endif
 endif
 ifeq ($(WEBOTS_USE_PKG_CONFIG),1)
  INCLUDE += $(call webots_pkg_config,--cflags webots-ode)
 endif
endif
