#             __________               __   ___.
#   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
#   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
#   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
#   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
#                     \/            \/     \/    \/            \/
#

BLUEDROID_DIR := $(ROOTDIR)/lib/bluedroid
BLUEDROID_SRC := $(call preprocess, $(BLUEDROID_DIR)/SOURCES)
BLUEDROID_OBJ := $(call c2obj, $(BLUEDROID_SRC))

OTHER_SRC += $(BLUEDROID_SRC)

LIBBLUEDROID := $(BUILDDIR)/lib/libbluedroid.a
CORE_LIBS := $(LIBBLUEDROID) $(CORE_LIBS) $(TLSFLIB)

INCLUDES += -I$(BLUEDROID_DIR)/export -I$(BLUEDROID_DIR)/include \
			-I$(BLUEDROID_DIR)/osi/include -I$(BLUEDROID_DIR)/sbc/decoder/include \
			-I$(BLUEDROID_DIR)/sbc/encoder/include -I$(BLUEDROID_DIR)/libldac/inc \
			-I$(BLUEDROID_DIR)/libldac/abr/inc -I$(BLUEDROID_DIR)/encoder_for_aptx/include \
			-I$(BLUEDROID_DIR)/encoder_for_aptxhd/include

# VisualOn fixed-point AAC-LC encoder, pinned by the source submodule.
VO_AAC_DIR := $(ROOTDIR)/lib/vo-aacenc
VO_AAC_SRC := $(wildcard $(VO_AAC_DIR)/aacenc/src/*.c) \
              $(VO_AAC_DIR)/aacenc/basic_op/basicop2.c \
              $(VO_AAC_DIR)/aacenc/basic_op/oper_32b.c
VO_AAC_OBJ := $(call c2obj, $(VO_AAC_SRC))
OTHER_SRC += $(VO_AAC_SRC)
INCLUDES += -I$(VO_AAC_DIR)/common/include
VO_AAC_PRIVATE_INCLUDES := -I$(VO_AAC_DIR)/aacenc/inc -I$(VO_AAC_DIR)/aacenc/basic_op
OTHER_INC += $(VO_AAC_PRIVATE_INCLUDES)
VO_AAC_FLAGS = $(CFLAGS) $(VO_AAC_PRIVATE_INCLUDES) -D__unused= \
               -Wno-undef -Wno-unused-parameter -fwrapv -fgnu89-inline

$(BUILDDIR)/lib/vo-aacenc/%.o: $(VO_AAC_DIR)/%.c
	$(SILENT)mkdir -p $(dir $@)
	$(call PRINTS,CC $(subst $(ROOTDIR)/,,$<))$(CC) $(VO_AAC_FLAGS) -c $< -o $@

BLUEDROID_FLAGS := $(CFLAGS) -Wno-undef -Wno-unused-parameter -Wno-format -D_32BIT_FIXED_POINT

$(BUILDDIR)/lib/bluedroid/%.o: $(BLUEDROID_DIR)/%.c
	$(SILENT)mkdir -p $(dir $@)
	$(call PRINTS,CC $(subst $(ROOTDIR)/,,$<))$(CC) \
		$(BLUEDROID_FLAGS) -c $< -o $@

$(LIBBLUEDROID): $(BLUEDROID_OBJ) $(VO_AAC_OBJ)
	$(SILENT)$(shell rm -f $@)
	$(call PRINTS,AR $(@F))$(AR) rcs $@ $^ >/dev/null