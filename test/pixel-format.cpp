/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2020, Kaaira Gupta
 * libcamera pixel format handling test
 */

#include <iostream>
#include <vector>

#include <libcamera/formats.h>
#include <libcamera/pixel_format.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/v4l2_pixelformat.h"

#include <libcamera/base/utils.h>

#include "test.h"

using namespace std;
using namespace libcamera;

class PixelFormatTest : public Test
{
protected:
	int run()
	{
		std::vector<std::pair<PixelFormat, const char *>> formatsMap{
			{ formats::R8, "R8" },
			{ formats::TP10, "TP10" },
			{ formats::SRGGB10_CSI2P, "SRGGB10_CSI2P" },
			{ PixelFormat(0, 0), "<INVALID>" },
			{ PixelFormat(0x20203843), "<C8  >" }
		};

		for (const auto &format : formatsMap) {
			if ((format.first).toString() != format.second) {
				cerr << "Failed to convert PixelFormat "
				     << utils::hex(format.first.fourcc()) << " to string"
				     << endl;
				return TestFail;
			}
		}

		if (PixelFormat().toString() != "<INVALID>") {
			cerr << "Failed to convert default PixelFormat to string"
			     << endl;
			return TestFail;
		}

		const PixelFormatInfo &tp10 = PixelFormatInfo::info(formats::TP10);
		const Size size(640, 480);

		if (!tp10.isValid() || tp10.bitsPerPixel != 15 ||
		    tp10.numPlanes() != 2 || tp10.stride(size.width, 0) != 856 ||
		    tp10.stride(size.width, 1) != 856 ||
		    tp10.planeSize(size, 0) != 856 * 480 ||
		    tp10.planeSize(size, 1) != 856 * 240) {
			cerr << "Invalid TP10 pixel format information" << endl;
			return TestFail;
		}

		const V4L2PixelFormat v4l2Tp10(V4L2_PIX_FMT_TP10);
		if (v4l2Tp10.toPixelFormat() != formats::TP10 ||
		    V4L2PixelFormat::fromPixelFormat(formats::TP10) !=
			std::vector<V4L2PixelFormat>{ v4l2Tp10 }) {
			cerr << "Invalid TP10 V4L2 pixel format mapping" << endl;
			return TestFail;
		}

		return TestPass;
	}
};

TEST_REGISTER(PixelFormatTest)
