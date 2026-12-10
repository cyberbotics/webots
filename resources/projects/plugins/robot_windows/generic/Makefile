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

# Webots Makefile system
#
# You may add some variable definitions hereafter to customize the build process
# See documentation in $(WEBOTS_HOME_PATH)/resources/Makefile.include

C_SOURCES = $(wildcard *.c)
LIBRARIES = -L"$(WEBOTS_CONTROLLER_LIB_PATH)" -lgeneric_robot_window
MAIN_TARGET_COPY = $(CURDIR)/$(MAIN_TARGET)

null :=
space := $(null) $(null)
WEBOTS_HOME_PATH?=$(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.os.include

ifeq ($(OSTYPE),linux)
 ifdef WEBOTS_GENERIC_WINDOW_RPATH_REL
  LIBRARIES += -Wl,-rpath,'$$ORIGIN'/$(WEBOTS_GENERIC_WINDOW_RPATH_REL)
 else
  LIBRARIES += -Wl,-rpath,'$$ORIGIN'/../../../../../lib/controller
 endif
endif

include $(WEBOTS_HOME_PATH)/resources/Makefile.include
