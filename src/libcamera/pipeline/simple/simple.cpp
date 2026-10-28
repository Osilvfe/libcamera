/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Laurent Pinchart
 * Copyright (C) 2019, Martijn Braam
 *
 * Pipeline handler for simple pipelines
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <stdint.h>
#include <string.h>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <linux/media-bus-format.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/color_space.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_flash.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/converter.h"
#include "libcamera/internal/converter/converter_v4l2_m2m.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#ifdef HAVE_SOFTWARE_ISP
#include "libcamera/internal/software_isp/software_isp.h"
#endif
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(SimplePipeline)

/* -----------------------------------------------------------------------------
 *
 * Overview
 * --------
 *
 * The SimplePipelineHandler relies on generic kernel APIs to control a camera
 * device, without any device-specific code and with limited device-specific
 * static data.
 *
 * To qualify for support by the simple pipeline handler, a device shall
 *
 * - be supported by V4L2 drivers, exposing the Media Controller API, the V4L2
 *   subdev APIs and the media bus format-based enumeration extension for the
 *   VIDIOC_ENUM_FMT ioctl ;
 * - not expose any device-specific API from drivers to userspace ;
 * - include one or more camera sensor media entities and one or more video
 *   capture devices ;
 * - have a capture pipeline with linear paths from the camera sensors to the
 *   video capture devices ; and
 * - have an optional memory-to-memory device to perform format conversion
 *   and/or scaling, exposed as a V4L2 M2M device.
 *
 * As devices that require a specific pipeline handler may still match the
 * above characteristics, the simple pipeline handler doesn't attempt to
 * automatically determine which devices it can support. It instead relies on
 * an explicit list of supported devices, provided in the supportedDevices
 * array.
 *
 * When matching a device, the pipeline handler enumerates all camera sensors
 * and attempts, for each of them, to find a path to a video capture video node.
 * It does so by using a breadth-first search to find the shortest path from the
 * sensor device to a valid capture device. This is guaranteed to produce a
 * valid path on devices with one only option and is a good heuristic on more
 * complex devices to skip paths that aren't suitable for the simple pipeline
 * handler. For instance, on the IPU-based i.MX6, the shortest path will skip
 * encoders and image converters, and it will end in a CSI capture device.
 * A more complex graph search algorithm could be implemented if a device that
 * would otherwise be compatible with the pipeline handler isn't correctly
 * handled by this heuristic.
 *
 * Once the camera data instances have been created, the match() function
 * creates a V4L2VideoDevice or V4L2Subdevice instance for each entity used by
 * any of the cameras and stores them in SimplePipelineHandler::entities_,
 * accessible by the SimpleCameraData class through the
 * SimplePipelineHandler::subdev() and SimplePipelineHandler::video() functions.
 * This avoids duplication of subdev instances between different cameras when
 * the same entity is used in multiple paths.
 *
 * Finally, all camera data instances are initialized to gather information
 * about the possible pipeline configurations for the corresponding camera. If
 * valid pipeline configurations are found, a Camera is registered for the
 * SimpleCameraData instance.
 *
 * Pipeline Traversal
 * ------------------
 *
 * During the breadth-first search, the pipeline is traversed from entity to
 * entity, by following media graph links from source to sink, starting at the
 * camera sensor.
 *
 * When reaching an entity (on its sink side), if the entity is a V4L2 subdev
 * that supports the streams API, the subdev internal routes are followed to
 * find the connected source pads. Otherwise all of the entity's source pads
 * are considered to continue the graph traversal. The pipeline handler
 * currently considers the default internal routes only and doesn't attempt to
 * setup custom routes. This can be extended if needed.
 *
 * The shortest path between the camera sensor and a video node is stored in
 * SimpleCameraData::entities_ as a list of SimpleCameraData::Entity structures,
 * ordered along the data path from the camera sensor to the video node. The
 * Entity structure stores a pointer to the MediaEntity, as well as information
 * about how it is connected in that particular path for later usage when
 * configuring the pipeline.
 *
 * Pipeline Configuration
 * ----------------------
 *
 * The simple pipeline handler configures the pipeline by propagating V4L2
 * subdev formats from the camera sensor to the video node. The format is first
 * set on the camera sensor's output, picking a resolution supported by the
 * sensor that best matches the needs of the requested streams. Then, on every
 * link in the pipeline, the format is retrieved on the link source and set
 * unmodified on the link sink.
 *
 * The best sensor resolution is selected using a heuristic that tries to
 * minimize the required bus and memory bandwidth, as the simple pipeline
 * handler is typically used on smaller, less powerful systems. To avoid the
 * need to upscale, the pipeline handler picks the smallest sensor resolution
 * large enough to accommodate the need of all streams. Resolutions that
 * significantly restrict the field of view are ignored.
 *
 * When initializating the camera data, the above format propagation procedure
 * is repeated for every media bus format and size supported by the camera
 * sensor. Upon reaching the video node, the pixel formats compatible with the
 * media bus format are enumerated. Each combination of the input media bus
 * format, output pixel format and output size are recorded in an instance of
 * the SimpleCameraData::Configuration structure, stored in the
 * SimpleCameraData::configs_ vector.
 *
 * Format Conversion and Scaling
 * -----------------------------
 *
 * The capture pipeline isn't expected to include a scaler, and if a scaler is
 * available, it is ignored when configuring the pipeline. However, the simple
 * pipeline handler supports optional memory-to-memory converters to scale the
 * image and convert it to a different pixel format. If such a converter is
 * present, the pipeline handler enumerates, for each pipeline configuration,
 * the pixel formats and sizes that the converter can produce for the output of
 * the capture video node, and stores the information in the outputFormats and
 * outputSizes of the SimpleCameraData::Configuration structure.
 *
 * Concurrent Access to Cameras
 * ----------------------------
 *
 * The cameras created by the same pipeline handler instance may share hardware
 * resources. For instances, a platform may have multiple CSI-2 receivers but a
 * single DMA engine, prohibiting usage of multiple cameras concurrently. This
 * depends heavily on the hardware architecture, which the simple pipeline
 * handler has no a priori knowledge of. The pipeline handler thus implements a
 * heuristic to handle sharing of hardware resources in a generic fashion.
 *
 * Two cameras are considered to be mutually exclusive if they share common
 * pads along the pipeline from the camera sensor to the video node. An entity
 * can thus be used concurrently by multiple cameras, as long as pads are
 * distinct.
 *
 * A resource reservation mechanism is implemented by the SimplePipelineHandler
 * acquirePipeline() and releasePipeline() functions to manage exclusive access
 * to pads. A camera reserves all the pads present in its pipeline when it is
 * started, and the start() function returns an error if any of the required
 * pads is already in use. When the camera is stopped, the pads it has reserved
 * are released.
 */

class SimplePipelineHandler;

struct SimpleFrameInfo {
	SimpleFrameInfo(uint32_t f, Request *r, bool m)
		: frame(f), request(r), metadataRequired(m), metadataProcessed(false)
	{
	}

	uint32_t frame;
	Request *request;
	bool metadataRequired;
	bool metadataProcessed;
};

class SimpleFrames
{
public:
	void create(Request *request, bool metadataRequested);
	void destroy(uint32_t frame);
	void clear();

	SimpleFrameInfo *find(uint32_t frame);

private:
	std::map<uint32_t, SimpleFrameInfo> frameInfo_;
};

void SimpleFrames::create(Request *request, bool metadataRequired)
{
	const uint32_t frame = request->sequence();
	auto [it, inserted] = frameInfo_.try_emplace(frame, frame, request, metadataRequired);
	ASSERT(inserted);
}

void SimpleFrames::destroy(uint32_t frame)
{
	frameInfo_.erase(frame);
}

void SimpleFrames::clear()
{
	frameInfo_.clear();
}

SimpleFrameInfo *SimpleFrames::find(uint32_t frame)
{
	auto info = frameInfo_.find(frame);
	if (info == frameInfo_.end())
		return nullptr;
	return &info->second;
}

struct SimplePipelineInfo {
	const char *driver;
	/*
	 * Each converter in the list contains the name
	 * and the number of streams it supports.
	 */
	std::vector<std::pair<const char *, unsigned int>> converters;
	/*
	 * Using Software ISP is to be enabled per driver.
	 *
	 * The Software ISP can't be used together with the converters.
	 */
	bool swIspEnabled;
	/*
	 * Optional standalone V4L2 M2M converter name from sysfs. Unlike media
	 * graph converters, this converter is required when specified.
	 */
	const char *converterDevice = nullptr;
};

namespace {

static const SimplePipelineInfo supportedDevices[] = {
	{ "dcmipp", {}, false },
	{ "imx7-csi", { { "pxp", 1 } }, true },
	{ "intel-ipu6", {}, true },
	{ "intel-ipu7", {}, true },
	{ "j721e-csi2rx", {}, true },
	{ "mtk-seninf", { { "mtk-mdp", 3 } }, false },
	{ "mxc-isi", {}, false },
	{ "qcom-camss", {}, false, "qcom-camera-icp-bps" },
	{ "sun6i-csi", {}, false },
};

bool isRaw(const StreamConfiguration &cfg)
{
	return libcamera::PixelFormatInfo::info(cfg.pixelFormat).colourEncoding ==
	       libcamera::PixelFormatInfo::ColourEncodingRAW;
}

std::string findVideoDevice(const std::string &name)
{
	const std::filesystem::path sysfs("/sys/class/video4linux");
	std::error_code error;

	for (std::filesystem::directory_iterator iter(sysfs, error), end;
	     !error && iter != end; iter.increment(error)) {
		std::ifstream nameFile(iter->path() / "name");
		std::string deviceName;

		if (!std::getline(nameFile, deviceName) || deviceName != name)
			continue;

		std::filesystem::path deviceNode =
			std::filesystem::path("/dev") / iter->path().filename();
		if (std::filesystem::exists(deviceNode, error) && !error)
			return deviceNode;
	}

	return {};
}

} /* namespace */

class SimpleCameraData : public Camera::Private
{
public:
	SimpleCameraData(SimplePipelineHandler *pipe,
			 unsigned int numStreams,
			 MediaEntity *sensor,
			 const std::set<MediaEntity *> &reservedEntities = {});

	bool isValid() const { return sensor_ != nullptr; }
	SimplePipelineHandler *pipe();

	int init();
	int setupLinks();
	int setupFormats(V4L2SubdeviceFormat *format,
			 V4L2Subdevice::Whence whence,
			 Transform transform = Transform::Identity);
	void imageBufferReady(FrameBuffer *buffer);
	void clearIncompleteRequests();
	void resetHardwareAe();
	void resetHardwareAwb();
	int handleFocusControls(Request *request);
	void updateAutoFocus(Request *request, const ControlList &metadata);
	int handleFlashControls(Request *request);
	int queueSingleFlash(Request *request);
	int triggerSingleFlash(Request *request);
	void frameStart(uint32_t sequence);
	void stopFlashes();
	void writeFlashMetadata(Request *request);

	unsigned int streamIndex(const Stream *stream) const
	{
		return stream - &streams_.front();
	}

	struct Entity {
		/* The media entity, always valid. */
		MediaEntity *entity;
		/*
		 * Whether or not the entity is a subdev that supports the
		 * routing API.
		 */
		bool supportsRouting;
		/*
		 * The local sink pad connected to the upstream entity, null for
		 * the camera sensor at the beginning of the pipeline.
		 */
		const MediaPad *sink;
		/*
		 * The local source pad connected to the downstream entity, null
		 * for the video node at the end of the pipeline.
		 */
		const MediaPad *source;
		/*
		 * The link on the source pad, to the downstream entity, null
		 * for the video node at the end of the pipeline.
		 */
		MediaLink *sourceLink;
	};

	struct Configuration {
		uint32_t code;
		Size sensorSize;
		PixelFormat captureFormat;
		Size captureSize;
		std::vector<PixelFormat> outputFormats;
		SizeRange outputSizes;
	};

	std::vector<Stream> streams_;
	Stream *rawStream_;

	/*
	 * All entities in the pipeline, from the camera sensor to the video
	 * node.
	 */
	std::list<Entity> entities_;
	std::unique_ptr<CameraSensor> sensor_;
	CameraLens *focusLens_;
	std::vector<CameraFlash *> flashes_;
	int32_t focusPosition_;
	int32_t focusMinimum_;
	int32_t focusMaximum_;
	V4L2VideoDevice *video_;
	V4L2Subdevice *frameStartEmitter_;
	uint32_t frameStartSequence_ = 0;
	std::map<uint64_t, uint32_t> frameStartSequences_;

	std::vector<Configuration> configs_;
	std::map<PixelFormat, std::vector<const Configuration *>> formats_;

	std::unique_ptr<DelayedControls> delayedCtrls_;

	std::vector<std::unique_ptr<FrameBuffer>> conversionBuffers_;
	struct RequestOutputs {
		Request *request;
		std::map<const Stream *, FrameBuffer *> outputs;
	};
	std::queue<RequestOutputs> conversionQueue_;
	bool useConversion_;

	std::unique_ptr<Converter> converter_;
	bool hardwareAeEnabled_ = false;
	unsigned int hardwareAeFramesUntilUpdate_ = 0;
	int32_t hardwareAeExposure_ = 0;
	int32_t hardwareAeExposureMin_ = 0;
	int32_t hardwareAeExposureMax_ = 0;
	int32_t hardwareAeGain_ = 0;
	int32_t hardwareAeGainMin_ = 0;
	int32_t hardwareAeGainMax_ = 0;
	bool hardwareAwbEnabled_ = false;
	unsigned int hardwareAwbFramesUntilUpdate_ = 0;
	int32_t hardwareAwbRed_ = 1024;
	int32_t hardwareAwbBlue_ = 1024;
#ifdef HAVE_SOFTWARE_ISP
	std::unique_ptr<SoftwareIsp> swIsp_;
#endif
	SimpleFrames frameInfo_;
	std::map<uint32_t, ControlList> sensorControls_;

private:
	enum class AfScanStage {
		Idle,
		Coarse,
		Fine,
	};

	int moveFocus(int32_t position);
	int startAutoFocus();
	void cancelAutoFocus();
	void advanceAutoFocus(int32_t focusFoM);
	void writeFocusMetadata(Request *request);

	int32_t afMode_;
	int32_t afState_;
	AfScanStage afScanStage_;
	int32_t afScanPosition_;
	int32_t afScanEnd_;
	int32_t afScanStep_;
	int32_t afCoarseStep_;
	int32_t afBestPosition_;
	int32_t afBestFoM_;
	int32_t afLockedFoM_;
	unsigned int afLowFocusFrames_;

	int32_t flashMode_;
	int32_t flashIntensity_;
	int32_t torchIntensity_;
	int32_t flashTimeout_;
	bool singleFlashArmed_;
	std::map<uint32_t, Request *> pendingSingleFlashes_;

	void tryPipeline(unsigned int code, const Size &size);
	static std::vector<const MediaPad *> routedSourcePads(MediaPad *sink);

	void tryCompleteRequest(Request *request);
	void conversionInputDone(FrameBuffer *buffer);
	void conversionOutputDone(FrameBuffer *buffer);
	int setHardwareAwbControls(int32_t red, int32_t blue);
	void processHardwareAe(FrameBuffer *buffer);
	void processHardwareAwb(FrameBuffer *buffer);

#ifdef HAVE_SOFTWARE_ISP
	void ispStatsReady(uint32_t frame, uint32_t bufferId);
	void metadataReady(uint32_t frame, const ControlList &metadata);
	void setSensorControls(const ControlList &sensorControls);
#endif
};

class SimpleCameraConfiguration : public CameraConfiguration
{
public:
	SimpleCameraConfiguration(Camera *camera, SimpleCameraData *data);

	Status validate() override;

	const SimpleCameraData::Configuration *pipeConfig() const
	{
		return pipeConfig_;
	}

	bool needConversion() const { return needConversion_; }
	const Transform &combinedTransform() const { return combinedTransform_; }

private:
	static constexpr unsigned int kNumBuffersDefault = 4;
	static constexpr unsigned int kNumBuffersMax = 32;

	/*
	 * The SimpleCameraData instance is guaranteed to be valid as long as
	 * the corresponding Camera instance is valid. In order to borrow a
	 * reference to the camera data, store a new reference to the camera.
	 */
	std::shared_ptr<Camera> camera_;
	SimpleCameraData *data_;

	const SimpleCameraData::Configuration *pipeConfig_;
	bool needConversion_;
	Transform combinedTransform_;
};

class SimplePipelineHandler : public PipelineHandler
{
public:
	SimplePipelineHandler(CameraManager *manager);

	std::unique_ptr<CameraConfiguration> generateConfiguration(Camera *camera,
								   Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	bool match(DeviceEnumerator *enumerator) override;

	V4L2VideoDevice *video(const MediaEntity *entity);
	V4L2Subdevice *subdev(const MediaEntity *entity);
	std::shared_ptr<MediaDevice> converter() { return converter_; }
	const std::string &converterDeviceNode() const { return converterDeviceNode_; }
	bool swIspEnabled() const { return swIspEnabled_; }

protected:
	int queueRequestDevice(Camera *camera, Request *request) override;

private:
	static constexpr unsigned int kMaxQueuedRequestsDevice = 4;
	static constexpr unsigned int kNumInternalBuffers = 4;

	struct EntityData {
		std::unique_ptr<V4L2VideoDevice> video;
		std::unique_ptr<V4L2Subdevice> subdev;
		std::map<const MediaPad *, SimpleCameraData *> owners;
	};

	SimpleCameraData *cameraData(Camera *camera)
	{
		return static_cast<SimpleCameraData *>(camera->_d());
	}

	bool matchDevice(std::shared_ptr<MediaDevice> media,
			 const SimplePipelineInfo &info,
			 DeviceEnumerator *enumerator);

	std::vector<MediaEntity *> locateSensors(MediaDevice *media);
	static int resetRoutingTable(V4L2Subdevice *subdev);

	const MediaPad *acquirePipeline(SimpleCameraData *data);
	void releasePipeline(SimpleCameraData *data);

	std::map<const MediaEntity *, EntityData> entities_;

	std::shared_ptr<MediaDevice> converter_;
	std::string converterDeviceNode_;
	bool swIspEnabled_;
};

/* -----------------------------------------------------------------------------
 * Camera Data
 */

SimpleCameraData::SimpleCameraData(SimplePipelineHandler *pipe,
				   unsigned int numStreams,
				   MediaEntity *sensor,
				   const std::set<MediaEntity *> &reservedEntities)
	: Camera::Private(pipe), streams_(numStreams), rawStream_(nullptr),
	  focusLens_(nullptr), focusPosition_(0), focusMinimum_(0),
	  focusMaximum_(0), afMode_(controls::AfModeManual),
	  afState_(controls::AfStateIdle), afScanStage_(AfScanStage::Idle),
	  afScanPosition_(0), afScanEnd_(0), afScanStep_(0), afCoarseStep_(0),
	  afBestPosition_(0), afBestFoM_(std::numeric_limits<int32_t>::min()),
	  afLockedFoM_(0), afLowFocusFrames_(0),
	  flashMode_(controls::draft::FlashModeOff), flashIntensity_(0),
	  torchIntensity_(0), flashTimeout_(0), singleFlashArmed_(false)
{
	/*
	 * Find the shortest path from the camera sensor to a video capture
	 * device using the breadth-first search algorithm. This heuristic will
	 * be most likely to skip paths that aren't suitable for the simple
	 * pipeline handler on more complex devices, and is guaranteed to
	 * produce a valid path on all devices that have a single option.
	 *
	 * For instance, on the IPU-based i.MX6Q, the shortest path will skip
	 * encoders and image converters, and will end in a CSI capture device.
	 */
	std::unordered_set<MediaEntity *> visited;
	std::queue<std::tuple<MediaEntity *, MediaPad *>> queue;

	/* Remember at each entity where we came from. */
	std::unordered_map<MediaEntity *, Entity> parents;
	MediaEntity *entity = nullptr;
	MediaEntity *video = nullptr;
	MediaPad *sinkPad;

	queue.push({ sensor, nullptr });

	while (!queue.empty()) {
		std::tie(entity, sinkPad) = queue.front();
		queue.pop();

		/* Found the capture device. */
		if (entity->function() == MEDIA_ENT_F_IO_V4L) {
			LOG(SimplePipeline, Debug)
				<< "Found capture device " << entity->name();
			video = entity;
			break;
		}

		visited.insert(entity);

		/*
		 * Add direct downstream entities to the search queue. If the
		 * current entity supports the subdev internal routing API,
		 * restrict the search to downstream entities reachable through
		 * active routes.
		 */

		std::vector<const MediaPad *> pads;
		bool supportsRouting = false;

		if (sinkPad) {
			pads = routedSourcePads(sinkPad);
			if (!pads.empty())
				supportsRouting = true;
		}

		if (pads.empty()) {
			for (const MediaPad *pad : entity->pads()) {
				if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
					continue;
				pads.push_back(pad);
			}
		}

		for (const MediaPad *pad : pads) {
			for (MediaLink *link : pad->links()) {
				MediaEntity *next = link->sink()->entity();
				if (reservedEntities.count(next))
					continue;
				if (visited.find(next) == visited.end()) {
					queue.push({ next, link->sink() });

					Entity e{ entity, supportsRouting, sinkPad, pad, link };
					parents.insert({ next, e });
				}
			}
		}
	}

	if (!video)
		return;

	/*
	 * With the parents, we can follow back our way from the capture device
	 * to the sensor. Store all the entities in the pipeline, from the
	 * camera sensor to the video node, in entities_.
	 */
	entities_.push_front({ entity, false, sinkPad, nullptr, nullptr });

	for (auto it = parents.find(entity); it != parents.end();
	     it = parents.find(entity)) {
		const Entity &e = it->second;
		entities_.push_front(e);
		entity = e.entity;
	}

	/* Finally also remember the sensor. */
	sensor_ = CameraSensorFactoryBase::create(sensor);
	if (!sensor_)
		return;

	const CameraSensorProperties::SensorDelays &delays = sensor_->sensorDelays();
	std::unordered_map<uint32_t, DelayedControls::ControlParams> params = {
		{ V4L2_CID_ANALOGUE_GAIN, { delays.gainDelay, false } },
		{ V4L2_CID_EXPOSURE, { delays.exposureDelay, false } },
	};
	if (sensor_->controls().count(V4L2_CID_VBLANK))
		params[V4L2_CID_VBLANK] = { delays.vblankDelay, true };
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), params);

	LOG(SimplePipeline, Debug)
		<< "Found pipeline: "
		<< utils::join(entities_, " -> ",
			       [](const Entity &e) {
				       std::string s = "[";
				       if (e.sink)
					       s += std::to_string(e.sink->index()) + '|';
				       s += e.entity->name();
				       if (e.source)
					       s += '|' + std::to_string(e.source->index());
				       s += ']';
				       return s;
			       });
}

SimplePipelineHandler *SimpleCameraData::pipe()
{
	return static_cast<SimplePipelineHandler *>(Camera::Private::pipe());
}

int SimpleCameraData::init()
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();
	int ret;

	/* Open the converter, if any. */
	std::shared_ptr<MediaDevice> converter = pipe->converter();
	if (!pipe->converterDeviceNode().empty()) {
		converter_ = std::make_unique<V4L2M2MConverter>(
			pipe->converterDeviceNode());
		if (!converter_->isValid()) {
			LOG(SimplePipeline, Error)
				<< "Failed to open required converter "
				<< pipe->converterDeviceNode();
			return -ENODEV;
		}

		converter_->inputBufferReady.connect(this, &SimpleCameraData::conversionInputDone);
		converter_->outputBufferReady.connect(this, &SimpleCameraData::conversionOutputDone);

		LOG(SimplePipeline, Warning)
			<< "Using hardware converter " << pipe->converterDeviceNode()
			<< " with output-luma AE and chroma AWB";
		hardwareAwbEnabled_ = true;

		const ControlInfoMap &sensorControls = sensor_->controls();
		auto exposure = sensorControls.find(V4L2_CID_EXPOSURE);
		auto gain = sensorControls.find(V4L2_CID_ANALOGUE_GAIN);
		if (exposure == sensorControls.end() || gain == sensorControls.end()) {
			LOG(SimplePipeline, Warning)
				<< "Sensor lacks exposure or analogue-gain control; hardware AE disabled";
		} else {
			hardwareAeExposureMin_ = exposure->second.min().get<int32_t>();
			hardwareAeExposureMax_ = exposure->second.max().get<int32_t>();
			hardwareAeGainMin_ = gain->second.min().get<int32_t>();
			hardwareAeGainMax_ = gain->second.max().get<int32_t>();
			hardwareAeEnabled_ = true;
		}
	} else if (converter) {
		converter_ = ConverterFactoryBase::create(converter);
		if (!converter_) {
			LOG(SimplePipeline, Warning)
				<< "Failed to create converter, disabling format conversion";
			converter_.reset();
		} else {
			converter_->inputBufferReady.connect(this, &SimpleCameraData::conversionInputDone);
			converter_->outputBufferReady.connect(this, &SimpleCameraData::conversionOutputDone);
		}
	}

#ifdef HAVE_SOFTWARE_ISP
	/* Instantiate Soft ISP if enabled and no converter is available. */
	if (!converter_ && pipe->swIspEnabled()) {
		swIsp_ = std::make_unique<SoftwareIsp>(pipe, sensor_.get(), &controlInfo_);
		if (!swIsp_->isValid()) {
			LOG(SimplePipeline, Warning)
				<< "Failed to create software ISP, disabling software debayering";
			swIsp_.reset();
		} else {
			swIsp_->inputBufferReady.connect(this, &SimpleCameraData::conversionInputDone);
			swIsp_->outputBufferReady.connect(this, &SimpleCameraData::conversionOutputDone);
			swIsp_->ispStatsReady.connect(this, &SimpleCameraData::ispStatsReady);
			swIsp_->metadataReady.connect(this, &SimpleCameraData::metadataReady);
			swIsp_->setSensorControls.connect(this, &SimpleCameraData::setSensorControls);
		}
	}
#endif

	video_ = pipe->video(entities_.back().entity);
	ASSERT(video_);

	/*
	 * Setup links first as some subdev drivers take active links into
	 * account to propagate TRY formats. Such is life :-(
	 */
	ret = setupLinks();
	if (ret < 0)
		return ret;

	/*
	 * Generate the list of possible pipeline configurations by trying each
	 * media bus format and size supported by the sensor.
	 */
	for (unsigned int code : sensor_->mbusCodes()) {
		for (const Size &size : sensor_->sizes(code))
			tryPipeline(code, size);
	}

	if (configs_.empty()) {
		LOG(SimplePipeline, Error) << "No valid configuration found";
		return -EINVAL;
	}

	/* Map the pixel formats to configurations. */
	for (const Configuration &config : configs_) {
		formats_[config.captureFormat].push_back(&config);

		for (PixelFormat fmt : config.outputFormats)
			formats_[fmt].push_back(&config);
	}

	properties_ = sensor_->properties();

	/*
	 * Expose the native actuator position until a module-specific conversion
	 * to the dioptre units used by LensPosition has been calibrated.
	 */
	focusLens_ = sensor_->focusLens();
	if (focusLens_) {
		auto focus = focusLens_->controls().find(V4L2_CID_FOCUS_ABSOLUTE);
		if (focus == focusLens_->controls().end()) {
			LOG(SimplePipeline, Warning)
				<< "Focus lens has no V4L2_CID_FOCUS_ABSOLUTE control";
			focusLens_ = nullptr;
		} else {
			ControlInfoMap::Map controlsMap(controlInfo_.begin(),
							 controlInfo_.end());
			const ControlValue manual(controls::AfModeManual);
			const ControlValue triggerStart(controls::AfTriggerStart);
			const ControlValue idle(controls::AfStateIdle);

			controlsMap.emplace(&controls::AfMode,
					    ControlInfo(controls::AfModeValues,
							manual));
			controlsMap.emplace(&controls::AfTrigger,
					    ControlInfo(controls::AfTriggerValues,
							triggerStart));
			controlsMap.emplace(&controls::AfState,
					    ControlInfo(controls::AfStateValues, idle));
			controlsMap.emplace(&controls::draft::FocusAbsolute,
					    focus->second);
			controlInfo_ = ControlInfoMap(std::move(controlsMap),
						  controls::controls);
			focusMinimum_ = focus->second.min().get<int32_t>();
			focusMaximum_ = focus->second.max().get<int32_t>();
			focusPosition_ = focus->second.def().get<int32_t>();
		}
	}

	for (const std::unique_ptr<CameraFlash> &flash : sensor_->flashes())
		flashes_.push_back(flash.get());

	if (!flashes_.empty()) {
		int32_t flashMin = std::numeric_limits<int32_t>::min();
		int32_t flashMax = std::numeric_limits<int32_t>::max();
		int32_t torchMin = std::numeric_limits<int32_t>::min();
		int32_t torchMax = std::numeric_limits<int32_t>::max();
		int32_t timeoutMin = std::numeric_limits<int32_t>::min();
		int32_t timeoutMax = std::numeric_limits<int32_t>::max();
		int32_t faultMax = 0;

		for (CameraFlash *flash : flashes_) {
			const ControlInfoMap &flashControls = flash->controls();
			const ControlInfo &flashInfo =
				flashControls.at(V4L2_CID_FLASH_INTENSITY);
			const ControlInfo &torchInfo =
				flashControls.at(V4L2_CID_FLASH_TORCH_INTENSITY);
			const ControlInfo &timeoutInfo =
				flashControls.at(V4L2_CID_FLASH_TIMEOUT);
			const ControlInfo &faultInfo =
				flashControls.at(V4L2_CID_FLASH_FAULT);

			flashMin = std::max(flashMin, flashInfo.min().get<int32_t>());
			flashMax = std::min(flashMax, flashInfo.max().get<int32_t>());
			torchMin = std::max(torchMin, torchInfo.min().get<int32_t>());
			torchMax = std::min(torchMax, torchInfo.max().get<int32_t>());
			timeoutMin = std::max(timeoutMin, timeoutInfo.min().get<int32_t>());
			timeoutMax = std::min(timeoutMax, timeoutInfo.max().get<int32_t>());
			faultMax |= faultInfo.max().get<int32_t>();
		}

		if (flashMin > flashMax || torchMin > torchMax ||
		    timeoutMin > timeoutMax) {
			LOG(SimplePipeline, Error)
				<< "Associated flash units have incompatible control ranges";
			flashes_.clear();
		} else {
			flashIntensity_ = flashMin;
			torchIntensity_ = torchMin;
			flashTimeout_ = std::clamp(100000, timeoutMin, timeoutMax);

			ControlInfoMap::Map controlsMap(controlInfo_.begin(),
							controlInfo_.end());
			const ControlValue off(controls::draft::FlashModeOff);
			const ControlValue ready(controls::draft::FlashStateReady);
			controlsMap.emplace(&controls::draft::FlashMode,
					    ControlInfo(controls::draft::FlashModeValues,
							off));
			controlsMap.emplace(&controls::draft::FlashIntensity,
					    ControlInfo(flashMin, flashMax, flashMin));
			controlsMap.emplace(&controls::draft::TorchIntensity,
					    ControlInfo(torchMin, torchMax, torchMin));
			controlsMap.emplace(&controls::draft::FlashTimeout,
					    ControlInfo(timeoutMin, timeoutMax,
							flashTimeout_));
			controlsMap.emplace(&controls::draft::FlashState,
					    ControlInfo(controls::draft::FlashStateValues,
							ready));
			controlsMap.emplace(&controls::draft::FlashFault,
					    ControlInfo(0, faultMax, 0));
			controlInfo_ = ControlInfoMap(std::move(controlsMap),
						      controls::controls);
		}
	}

	/* Find the first subdev that can generate a frame start signal, if any. */
	frameStartEmitter_ = nullptr;
	for (const Entity &entity : entities_) {
		V4L2Subdevice *sd = pipe->subdev(entity.entity);
		if (!sd || !sd->supportsFrameStartEvent())
			continue;

		LOG(SimplePipeline, Debug)
			<< "Using frameStart signal from '"
			<< entity.entity->name() << "'";
		frameStartEmitter_ = sd;
		break;
	}

	return 0;
}

int SimpleCameraData::moveFocus(int32_t position)
{
	position = std::clamp(position, focusMinimum_, focusMaximum_);
	int ret = focusLens_->setFocusPosition(position);
	if (ret < 0) {
		LOG(SimplePipeline, Error)
			<< "Failed to move focus lens to " << position << ": " << ret;
		return ret;
	}

	focusPosition_ = position;
	return 0;
}

int SimpleCameraData::startAutoFocus()
{
	afCoarseStep_ = std::max(1, (focusMaximum_ - focusMinimum_ + 9) / 10);
	afScanStage_ = AfScanStage::Coarse;
	afScanPosition_ = focusMinimum_;
	afScanEnd_ = focusMaximum_;
	afScanStep_ = afCoarseStep_;
	afBestPosition_ = focusPosition_;
	afBestFoM_ = std::numeric_limits<int32_t>::min();
	afLowFocusFrames_ = 0;

	int ret = moveFocus(afScanPosition_);
	if (ret < 0) {
		afScanStage_ = AfScanStage::Idle;
		afState_ = controls::AfStateFailed;
		return ret;
	}

	afState_ = controls::AfStateScanning;
	return 0;
}

void SimpleCameraData::cancelAutoFocus()
{
	afScanStage_ = AfScanStage::Idle;
	afState_ = controls::AfStateIdle;
	afLowFocusFrames_ = 0;
}

void SimpleCameraData::advanceAutoFocus(int32_t focusFoM)
{
	if (afScanStage_ == AfScanStage::Idle) {
		if (afMode_ != controls::AfModeContinuous ||
		    afState_ != controls::AfStateFocused || afLockedFoM_ <= 0)
			return;

		if (static_cast<int64_t>(focusFoM) * 100 <
		    static_cast<int64_t>(afLockedFoM_) * 65)
			afLowFocusFrames_++;
		else {
			afLowFocusFrames_ = 0;
			afLockedFoM_ = std::max(afLockedFoM_, focusFoM);
		}

		if (afLowFocusFrames_ >= 3)
			startAutoFocus();
		return;
	}

	if (focusFoM > afBestFoM_) {
		afBestFoM_ = focusFoM;
		afBestPosition_ = afScanPosition_;
	}

	if (afScanPosition_ < afScanEnd_) {
		afScanPosition_ = std::min(afScanEnd_,
					   afScanPosition_ + afScanStep_);
		if (moveFocus(afScanPosition_) < 0) {
			afScanStage_ = AfScanStage::Idle;
			afState_ = controls::AfStateFailed;
		}
		return;
	}

	if (afScanStage_ == AfScanStage::Coarse) {
		const int32_t coarseBest = afBestPosition_;
		afScanStage_ = AfScanStage::Fine;
		afScanPosition_ = std::max(focusMinimum_,
					   coarseBest - afCoarseStep_);
		afScanEnd_ = std::min(focusMaximum_,
				      coarseBest + afCoarseStep_);
		afScanStep_ = std::max(1, afCoarseStep_ / 4);
		afBestFoM_ = std::numeric_limits<int32_t>::min();
		afBestPosition_ = coarseBest;
		if (moveFocus(afScanPosition_) < 0) {
			afScanStage_ = AfScanStage::Idle;
			afState_ = controls::AfStateFailed;
		}
		return;
	}

	afScanStage_ = AfScanStage::Idle;
	afLockedFoM_ = std::max(0, afBestFoM_);
	if (moveFocus(afBestPosition_) < 0) {
		afState_ = controls::AfStateFailed;
		return;
	}

	afState_ = afLockedFoM_ > 0 ? controls::AfStateFocused
					    : controls::AfStateFailed;
	LOG(SimplePipeline, Info)
		<< "Autofocus selected native position " << afBestPosition_
		<< " with FoM " << afLockedFoM_;
}

void SimpleCameraData::writeFocusMetadata(Request *request)
{
	ControlList &metadata = request->_d()->metadata();
	metadata.set(controls::AfMode, afMode_);
	metadata.set(controls::AfState, afState_);
	metadata.set(controls::draft::FocusAbsolute, focusPosition_);
}

int SimpleCameraData::handleFocusControls(Request *request)
{
	if (!focusLens_)
		return 0;

	const auto &mode = request->controls().get(controls::AfMode);
	if (mode && *mode != afMode_) {
		afMode_ = *mode;
		cancelAutoFocus();
		if (afMode_ == controls::AfModeContinuous) {
			int ret = startAutoFocus();
			if (ret < 0)
				return ret;
		}
	}

	const auto &trigger = request->controls().get(controls::AfTrigger);
	if (trigger && afMode_ == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart &&
		    afState_ != controls::AfStateScanning) {
			int ret = startAutoFocus();
			if (ret < 0)
				return ret;
		} else if (*trigger == controls::AfTriggerCancel) {
			cancelAutoFocus();
		}
	}

	const auto &position =
		request->controls().get(controls::draft::FocusAbsolute);
	if (position && afMode_ == controls::AfModeManual) {
		int ret = moveFocus(*position);
		if (ret < 0)
			return ret;
	}

	writeFocusMetadata(request);
	return 0;
}

void SimpleCameraData::stopFlashes()
{
	for (CameraFlash *flash : flashes_) {
		int ret = flash->stop();
		if (ret)
			LOG(SimplePipeline, Error)
				<< "Failed to stop flash '" << flash->model() << "'";
	}

	flashMode_ = controls::draft::FlashModeOff;
	singleFlashArmed_ = false;
	pendingSingleFlashes_.clear();
}

int SimpleCameraData::handleFlashControls(Request *request)
{
	if (flashes_.empty())
		return 0;

	const auto &mode = request->controls().get(controls::draft::FlashMode);
	const auto &flashIntensity =
		request->controls().get(controls::draft::FlashIntensity);
	const auto &torchIntensity =
		request->controls().get(controls::draft::TorchIntensity);
	const auto &timeout = request->controls().get(controls::draft::FlashTimeout);

	int32_t nextMode = mode.value_or(flashMode_);
	int32_t nextFlashIntensity = flashIntensity.value_or(flashIntensity_);
	int32_t nextTorchIntensity = torchIntensity.value_or(torchIntensity_);
	int32_t nextTimeout = timeout.value_or(flashTimeout_);
	bool update = mode || flashIntensity || torchIntensity || timeout;
	int ret = 0;

	if (update) {
		switch (nextMode) {
		case controls::draft::FlashModeOff:
			stopFlashes();
			break;

		case controls::draft::FlashModeTorch:
			for (CameraFlash *flash : flashes_) {
				ret = flash->setTorch(nextTorchIntensity);
				if (ret)
					break;
			}
			break;

		case controls::draft::FlashModeSingle:
			for (CameraFlash *flash : flashes_) {
				ret = flash->prepareFlash(nextFlashIntensity,
							  nextTimeout);
				if (ret)
					break;
			}
			break;

		default:
			ret = -EINVAL;
			break;
		}
	}

	ControlList &metadata = request->_d()->metadata();
	if (ret) {
		stopFlashes();
		metadata.set(controls::draft::FlashMode,
			     controls::draft::FlashModeOff);
		metadata.set(controls::draft::FlashState,
			     controls::draft::FlashStateFault);
		metadata.set(controls::draft::FlashFault, 0);
		return ret;
	}

	flashMode_ = nextMode;
	flashIntensity_ = nextFlashIntensity;
	torchIntensity_ = nextTorchIntensity;
	flashTimeout_ = nextTimeout;
	metadata.set(controls::draft::FlashMode, nextMode);
	metadata.set(controls::draft::FlashIntensity, nextFlashIntensity);
	metadata.set(controls::draft::TorchIntensity, nextTorchIntensity);
	metadata.set(controls::draft::FlashTimeout, nextTimeout);
	metadata.set(controls::draft::FlashState,
		     nextMode == controls::draft::FlashModeOff
			     ? controls::draft::FlashStateReady
			     : controls::draft::FlashStateActive);
	metadata.set(controls::draft::FlashFault, 0);

	return 0;
}

int SimpleCameraData::queueSingleFlash(Request *request)
{
	const auto &mode = request->_d()->metadata().get(controls::draft::FlashMode);
	if (!mode || *mode != controls::draft::FlashModeSingle)
		return 0;

	/* Single is edge-triggered and must not carry over to another request. */
	flashMode_ = controls::draft::FlashModeOff;

	if (!frameStartEmitter_)
		return triggerSingleFlash(request);

	/* There is no preceding frame start for the first request. */
	if (!request->sequence())
		return triggerSingleFlash(request);

	/*
	 * The CSI-2 sequence counts sensor frames, including frames dropped while
	 * the software ISP has no input buffer. Track the request itself and use
	 * the conversion queue to identify the preceding captured frame instead.
	 */
	LOG(SimplePipeline, Debug)
		<< "Queueing single flash for request " << request->sequence();
	auto [it, inserted] = pendingSingleFlashes_.try_emplace(request->sequence(),
								 request);
	return inserted ? 0 : -EEXIST;
}

int SimpleCameraData::triggerSingleFlash(Request *request)
{
	for (CameraFlash *flash : flashes_) {
		int ret = flash->strobe();
		if (ret) {
			stopFlashes();
			request->_d()->metadata().set(controls::draft::FlashState,
						      controls::draft::FlashStateFault);
			return ret;
		}
	}

	LOG(SimplePipeline, Debug)
		<< "Triggered single flash for request " << request->sequence();
	singleFlashArmed_ = true;
	return 0;
}

void SimpleCameraData::frameStart(uint32_t hardwareSequence)
{
	const uint32_t sequence = frameStartSequence_++;
	/* Capture buffer timestamps and the steady clock share the monotonic clock. */
	const auto now = utils::clock::now().time_since_epoch();
	const uint64_t timestamp =
		std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
	frameStartSequences_.emplace(timestamp, sequence);
	while (frameStartSequences_.size() > 64)
		frameStartSequences_.erase(frameStartSequences_.begin());

	delayedCtrls_->applyControls(sequence);
	LOG(SimplePipeline, Debug)
		<< "Frame start " << sequence
		<< " (hardware sequence " << hardwareSequence << ')';

	uint32_t targetSequence;
	if (useConversion_) {
		if (conversionQueue_.empty())
			return;

		const uint32_t headSequence =
			conversionQueue_.front().request->sequence();
		LOG(SimplePipeline, Debug)
				<< "Conversion queue head request "
				<< headSequence;
		targetSequence = headSequence + 1;
	} else {
		targetSequence = sequence + 1;
	}

	auto flash = pendingSingleFlashes_.find(targetSequence);
	if (flash == pendingSingleFlashes_.end())
		return;

	Request *request = flash->second;
	pendingSingleFlashes_.erase(flash);

	int ret = triggerSingleFlash(request);
	if (ret < 0)
		LOG(SimplePipeline, Error)
			<< "Failed to trigger single flash for request "
			<< request->sequence();
}

void SimpleCameraData::writeFlashMetadata(Request *request)
{
	if (flashes_.empty())
		return;

	ControlList &metadata = request->_d()->metadata();
	int32_t fault = 0;
	bool strobing = false;
	bool accessError =
		metadata.get(controls::draft::FlashState) ==
		controls::draft::FlashStateFault;

	for (CameraFlash *flash : flashes_) {
		bool unitStrobing;
		int32_t unitFault;
		int ret = flash->status(&unitStrobing, &unitFault);
		if (ret)
			accessError = true;
		else {
			strobing |= unitStrobing;
			fault |= unitFault;
		}
	}

	metadata.set(controls::draft::FlashFault, fault);
	const int32_t unexpectedFault =
		fault & ~static_cast<int32_t>(V4L2_FLASH_FAULT_TIMEOUT);
	if (accessError || unexpectedFault) {
		metadata.set(controls::draft::FlashState,
			     controls::draft::FlashStateFault);
		return;
	}

	const int32_t mode = metadata.get(controls::draft::FlashMode)
				     .value_or(controls::draft::FlashModeOff);
	metadata.set(controls::draft::FlashState,
		     mode == controls::draft::FlashModeOff && !strobing
			     ? controls::draft::FlashStateReady
			     : controls::draft::FlashStateActive);

	/* Return to a defined Off mode once the hardware timeout has expired. */
	if (singleFlashArmed_ &&
	    (!strobing || (fault & V4L2_FLASH_FAULT_TIMEOUT)))
		stopFlashes();
}

void SimpleCameraData::updateAutoFocus(Request *request,
				       const ControlList &metadata)
{
	const int32_t framePosition =
		request->_d()->metadata()
			.get(controls::draft::FocusAbsolute)
			.value_or(focusPosition_);
	const auto &focusFoM = metadata.get(controls::FocusFoM);
	if (focusFoM && afMode_ != controls::AfModeManual)
		advanceAutoFocus(*focusFoM);

	writeFocusMetadata(request);
	request->_d()->metadata().set(controls::draft::FocusAbsolute,
				    framePosition);
}

/*
 * Generate a list of supported pipeline configurations for a sensor media bus
 * code and size.
 *
 * First propagate the media bus code and size through the pipeline from the
 * camera sensor to the video node. Then, query the video node for all supported
 * pixel formats compatible with the media bus code. For each pixel format, store
 * a full pipeline configuration in the configs_ vector.
 */
void SimpleCameraData::tryPipeline(unsigned int code, const Size &size)
{
	/*
	 * Propagate the format through the pipeline, and enumerate the
	 * corresponding possible V4L2 pixel formats on the video node.
	 */
	V4L2SubdeviceFormat format{};
	format.code = code;
	format.size = size;

	int ret = setupFormats(&format, V4L2Subdevice::TryFormat);
	if (ret < 0) {
		/* Pipeline configuration failed, skip this configuration. */
		format.code = code;
		format.size = size;
		LOG(SimplePipeline, Debug)
			<< "Sensor format " << format
			<< " not supported for this pipeline";
		return;
	}

	V4L2VideoDevice::Formats videoFormats = video_->formats(format.code);

	LOG(SimplePipeline, Debug)
		<< "Adding configuration for " << format.size
		<< " in pixel formats [ "
		<< utils::join(videoFormats, ", ",
			       [](const auto &f) {
				       return f.first.toString();
			       })
		<< " ]";

	for (const auto &videoFormat : videoFormats) {
		PixelFormat pixelFormat = videoFormat.first.toPixelFormat(false);
		if (!pixelFormat) {
			LOG(SimplePipeline, Debug)
				<< "Unsupported V4L2 pixel format "
				<< videoFormat.first.toString();

			continue;
		}

		Configuration config;
		config.code = code;
		config.sensorSize = size;
		config.captureFormat = pixelFormat;
		config.captureSize = format.size;

		if (converter_) {
			config.outputFormats = converter_->formats(pixelFormat);
			config.outputSizes = pipe()->converterDeviceNode().empty() ?
				converter_->sizes(format.size) : SizeRange(format.size);
#ifdef HAVE_SOFTWARE_ISP
		} else if (swIsp_) {
			config.outputFormats = swIsp_->formats(pixelFormat);
			config.outputSizes = swIsp_->sizes(pixelFormat, format.size);
			if (config.outputFormats.empty()) {
				/* Do not use swIsp for unsupported pixelFormat's. */
				config.outputFormats = { pixelFormat };
				config.outputSizes = config.captureSize;
			}
#endif
		} else {
			config.outputFormats = { pixelFormat };
			config.outputSizes = config.captureSize;
		}

		configs_.push_back(config);
	}
}

int SimpleCameraData::setupLinks()
{
	int ret;

	/*
	 * Configure all links along the pipeline. Some entities may not allow
	 * multiple sink links to be enabled together, even on different sink
	 * pads. We must thus start by disabling all sink links (but the one we
	 * want to enable) before enabling the pipeline link.
	 *
	 * The entities_ list stores entities along with their source link. We
	 * need to process the link in the context of the sink entity, so
	 * record the source link of the current entity as the sink link of the
	 * next entity, and skip the first entity in the loop.
	 */
	MediaLink *sinkLink = nullptr;

	for (SimpleCameraData::Entity &e : entities_) {
		if (!sinkLink) {
			sinkLink = e.sourceLink;
			continue;
		}

		for (MediaPad *pad : e.entity->pads()) {
			/*
			 * If the entity supports the V4L2 internal routing API,
			 * assume that it may carry multiple independent streams
			 * concurrently, and only disable links on the sink and
			 * source pads used by the pipeline.
			 */
			if (e.supportsRouting && pad != e.sink && pad != e.source)
				continue;

			for (MediaLink *link : pad->links()) {
				if (link == sinkLink)
					continue;

				if ((link->flags() & MEDIA_LNK_FL_ENABLED) &&
				    !(link->flags() & MEDIA_LNK_FL_IMMUTABLE)) {
					ret = link->setEnabled(false);
					if (ret < 0)
						return ret;
				}
			}
		}

		if (!(sinkLink->flags() & MEDIA_LNK_FL_ENABLED)) {
			ret = sinkLink->setEnabled(true);
			if (ret < 0)
				return ret;
		}

		sinkLink = e.sourceLink;
	}

	return 0;
}

int SimpleCameraData::setupFormats(V4L2SubdeviceFormat *format,
				   V4L2Subdevice::Whence whence,
				   Transform transform)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();
	int ret;

	/*
	 * Configure the format on the sensor output and propagate it through
	 * the pipeline.
	 */
	ret = sensor_->setFormat(format, transform);
	if (ret < 0)
		return ret;

	for (const Entity &e : entities_) {
		if (!e.sourceLink)
			break;

		MediaLink *link = e.sourceLink;
		MediaPad *source = link->source();
		MediaPad *sink = link->sink();

		if (source->entity() != sensor_->entity()) {
			V4L2Subdevice *subdev = pipe->subdev(source->entity());
			ret = subdev->getFormat(source->index(), format, whence);
			if (ret < 0)
				return ret;
		}

		if (sink->entity()->function() != MEDIA_ENT_F_IO_V4L) {
			V4L2SubdeviceFormat sourceFormat = *format;

			V4L2Subdevice *subdev = pipe->subdev(sink->entity());
			ret = subdev->setFormat(sink->index(), format, whence);
			if (ret < 0)
				return ret;

			if (format->code != sourceFormat.code ||
			    format->size != sourceFormat.size) {
				LOG(SimplePipeline, Debug)
					<< "Source '" << source->entity()->name()
					<< "':" << source->index()
					<< " produces " << sourceFormat
					<< ", sink '" << sink->entity()->name()
					<< "':" << sink->index()
					<< " requires " << *format;
				return -EINVAL;
			}
		}

		LOG(SimplePipeline, Debug)
			<< "Link " << *link << ": configured with format "
			<< *format;
	}

	return 0;
}

void SimpleCameraData::imageBufferReady(FrameBuffer *buffer)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();

	/*
	 * If an error occurred during capture, or if the buffer was cancelled,
	 * complete the request, even if the converter is in use as there's no
	 * point converting an erroneous buffer.
	 */
	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		if (!useConversion_ || rawStream_) {
			/* No conversion, just complete the request. */
			Request *request = buffer->request();
			pipe->completeBuffer(request, buffer);
			SimpleFrameInfo *info = frameInfo_.find(request->sequence());
			if (info)
				info->metadataRequired = false;
			tryCompleteRequest(request);
			return;
		}

		/*
		 * The converter or Software ISP is in use. Requeue the internal
		 * buffer for capture (unless the stream is being stopped), and
		 * complete the request with all the user-facing buffers.
		 */
		if (buffer->metadata().status != FrameMetadata::FrameCancelled)
			video_->queueBuffer(buffer);

		if (conversionQueue_.empty())
			return;

		const RequestOutputs &outputs = conversionQueue_.front();
		for (auto &[stream, buf] : outputs.outputs)
			pipe->completeBuffer(outputs.request, buf);
		SimpleFrameInfo *info = frameInfo_.find(outputs.request->sequence());
		if (info)
			info->metadataRequired = false;
		sensorControls_.erase(outputs.request->sequence());
		tryCompleteRequest(outputs.request);
		conversionQueue_.pop();

		return;
	}

	/*
	 * Record the sensor's timestamp in the request metadata. The request
	 * needs to be obtained from the user-facing buffer, as internal
	 * buffers are free-wheeling and have no request associated with them.
	 *
	 * \todo The sensor timestamp should be better estimated by connecting
	 * to the V4L2Device::frameStart signal if the platform provides it.
	 */
	Request *request = buffer->request();

	if (useConversion_ && !conversionQueue_.empty()) {
		const std::map<const Stream *, FrameBuffer *> &outputs =
			conversionQueue_.front().outputs;
		if (!outputs.empty()) {
			FrameBuffer *outputBuffer = outputs.begin()->second;
			if (outputBuffer)
				request = outputBuffer->request();
		}
	}

	if (request)
		request->_d()->metadata().set(controls::SensorTimestamp,
					      buffer->metadata().timestamp);

	/*
	 * Queue the captured and the request buffer to the converter or Software
	 * ISP if format conversion is needed. If there's no queued request, just
	 * requeue the captured buffer for capture.
	 */
	if (useConversion_) {
		if (conversionQueue_.empty()) {
			if (!rawStream_)
				video_->queueBuffer(buffer);
			return;
		}

#ifdef HAVE_SOFTWARE_ISP
		if (!converter_) {
			/*
			 * Bind the controls in effect for the captured RAW frame to
			 * the request before handing the buffer to the asynchronous
			 * software ISP. Frame start sequences include frames skipped
			 * while no input buffer is queued; request sequences do not.
			 */
			const uint32_t requestSequence = request->sequence();
			uint32_t sensorSequence = buffer->metadata().sequence;

			if (frameStartEmitter_) {
				auto frameStart = frameStartSequences_.upper_bound(
					buffer->metadata().timestamp);
				if (frameStart != frameStartSequences_.begin()) {
					--frameStart;
					sensorSequence = frameStart->second;
				} else {
					LOG(SimplePipeline, Warning)
						<< "No frame start before captured buffer "
						<< buffer->metadata().sequence
						<< " timestamp "
						<< buffer->metadata().timestamp;
				}
			}

			sensorControls_.insert_or_assign(
				requestSequence, delayedCtrls_->get(sensorSequence));

			LOG(SimplePipeline, Debug)
				<< "Assigning sensor frame " << sensorSequence
				<< " controls to request " << requestSequence;

			/*
			 * request->sequence() cannot be retrieved from `buffer' inside
			 * queueBuffers because unique_ptr's make buffer->request() invalid
			 * already here.
			 */
			swIsp_->queueBuffers(requestSequence, buffer,
					     conversionQueue_.front().outputs);
		} else {
			converter_->queueBuffers(buffer, conversionQueue_.front().outputs);
		}
#else
		ASSERT(converter_);
		converter_->queueBuffers(buffer, conversionQueue_.front().outputs);
#endif

		conversionQueue_.pop();
		return;
	}

	/* Otherwise simply complete the request. */
	pipe->completeBuffer(request, buffer);
	tryCompleteRequest(request);
}

void SimpleCameraData::clearIncompleteRequests()
{
	while (!conversionQueue_.empty()) {
		sensorControls_.erase(conversionQueue_.front().request->sequence());
		pipe()->cancelRequest(conversionQueue_.front().request);
		conversionQueue_.pop();
	}
}

void SimpleCameraData::tryCompleteRequest(Request *request)
{
	if (request->hasPendingBuffers())
		return;

	SimpleFrameInfo *info = frameInfo_.find(request->sequence());
	if (!info) {
		/* Something is really wrong, let's return. */
		return;
	}

	if (info->metadataRequired && !info->metadataProcessed)
		return;

	writeFlashMetadata(request);
	frameInfo_.destroy(info->frame);
	pipe()->completeRequest(request);
}

void SimpleCameraData::conversionInputDone(FrameBuffer *buffer)
{
	if (rawStream_) {
		/* Complete the input buffer as with raw-only processing. */
		Request *request = buffer->request();
		if (pipe()->completeBuffer(request, buffer))
			tryCompleteRequest(request);
	} else {
		/* Queue the input buffer back for capture. */
		video_->queueBuffer(buffer);
	}
}

void SimpleCameraData::resetHardwareAe()
{
	if (!hardwareAeEnabled_)
		return;

	const std::vector<uint32_t> ids = {
		V4L2_CID_EXPOSURE,
		V4L2_CID_ANALOGUE_GAIN,
	};
	ControlList controls = sensor_->getControls(ids);
	if (!controls.contains(V4L2_CID_EXPOSURE) ||
	    !controls.contains(V4L2_CID_ANALOGUE_GAIN)) {
		LOG(SimplePipeline, Warning)
			<< "Failed to read initial sensor controls; hardware AE disabled";
		hardwareAeEnabled_ = false;
		return;
	}

	hardwareAeExposure_ = controls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	hardwareAeGain_ = controls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	hardwareAeFramesUntilUpdate_ = 0;

	LOG(SimplePipeline, Debug)
		<< "Hardware AE starts at exposure " << hardwareAeExposure_
		<< " gain " << hardwareAeGain_;
}

int SimpleCameraData::setHardwareAwbControls(int32_t red, int32_t blue)
{
	ControlList controls;
	controls.set(V4L2_CID_RED_BALANCE, red);
	controls.set(V4L2_CID_BLUE_BALANCE, blue);

	bool applied = false;
	for (Stream &stream : streams_) {
		if (!converter_->isConfigured(&stream))
			continue;

		int ret = converter_->applyControls(&stream, controls);
		if (ret)
			return ret;
		applied = true;
	}

	return applied ? 0 : -EINVAL;
}

void SimpleCameraData::resetHardwareAwb()
{
	static constexpr int32_t kBalanceUnit = 1024;

	if (!hardwareAwbEnabled_ || !useConversion_)
		return;

	hardwareAwbRed_ = kBalanceUnit;
	hardwareAwbBlue_ = kBalanceUnit;
	hardwareAwbFramesUntilUpdate_ = 0;
	int ret = setHardwareAwbControls(hardwareAwbRed_, hardwareAwbBlue_);
	if (ret) {
		LOG(SimplePipeline, Warning)
			<< "Hardware converter lacks white-balance controls; AWB disabled";
		hardwareAwbEnabled_ = false;
	}
}

void SimpleCameraData::processHardwareAe(FrameBuffer *buffer)
{
	/*
	 * Leave enough time for the two-frame sensor delay and the converter's
	 * internal capture queue before using the next output sample.
	 */
	static constexpr unsigned int kUpdateInterval = 8;
	static constexpr unsigned int kSampleStep = 16;
	static constexpr double kBlackLevel = 16.0;
	static constexpr double kTargetMean = 112.0;
	static constexpr double kTargetTolerance = 8.0;
	static constexpr double kMaximumStep = 2.0;
	static constexpr double kHighlightLimit = 0.03;
	static constexpr double kHighlightSevere = 0.06;
	static constexpr double kHighlightFloor = 80.0;
	static constexpr unsigned int kHighlightCode = 250;

	if (!hardwareAeEnabled_)
		return;

	if (hardwareAeFramesUntilUpdate_) {
		--hardwareAeFramesUntilUpdate_;
		return;
	}
	hardwareAeFramesUntilUpdate_ = kUpdateInterval;

	Request *request = buffer->request();
	const StreamConfiguration *configuration = nullptr;
	for (const auto &[stream, output] : request->buffers()) {
		if (output == buffer) {
			configuration = &stream->configuration();
			break;
		}
	}

	if (!configuration || configuration->pixelFormat != formats::NV12)
		return;

	const unsigned int width = configuration->size.width;
	const unsigned int height = configuration->size.height;
	const unsigned int stride = configuration->stride;
	if (!width || !height || stride < width || buffer->planes().empty())
		return;

	DmaSyncer sync(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
	MappedFrameBuffer mapped(buffer, MappedFrameBuffer::MapFlag::Read);
	if (!mapped.isValid() || mapped.planes().empty() ||
	    mapped.planes()[0].size() < static_cast<size_t>(stride) * height) {
		LOG(SimplePipeline, Warning)
			<< "Failed to map hardware ISP output for AE statistics";
		return;
	}

	const Span<uint8_t> &luma = mapped.planes()[0];
	uint64_t sum = 0;
	uint64_t samples = 0;
	uint64_t clipped = 0;
	for (unsigned int y = kSampleStep / 2; y < height; y += kSampleStep) {
		const uint8_t *row = luma.data() + static_cast<size_t>(y) * stride;
		for (unsigned int x = kSampleStep / 2; x < width; x += kSampleStep) {
			const unsigned int value = row[x];

			sum += value;
			if (value >= kHighlightCode)
				++clipped;
			++samples;
		}
	}

	if (!samples)
		return;

	const double mean = static_cast<double>(sum) / samples;
	const double clipRatio = static_cast<double>(clipped) / samples;
	double target = kTargetMean;

	if (clipRatio > kHighlightSevere && mean > kHighlightFloor)
		target = std::min(target, mean * 0.85);
	else if (clipRatio > kHighlightLimit && mean > kHighlightFloor)
		target = std::min(target, mean);

	LOG(SimplePipeline, Debug)
		<< "Hardware AE mean " << mean << " clip " << clipRatio
		<< " target " << target << " exposure "
		<< hardwareAeExposure_ << " gain " << hardwareAeGain_;

	if (mean >= target - kTargetTolerance &&
	    mean <= target + kTargetTolerance)
		return;

	const double signal = std::max(mean - kBlackLevel, 1.0);
	const double targetSignal = std::max(target - kBlackLevel, 1.0);
	const double factor = std::clamp(targetSignal / signal,
					 1.0 / kMaximumStep, kMaximumStep);
	const double targetProduct = static_cast<double>(hardwareAeExposure_) *
				     hardwareAeGain_ * factor;
	int32_t exposure = hardwareAeExposure_;
	int32_t gain = hardwareAeGain_;

	if (factor > 1.0) {
		exposure = std::clamp<int32_t>(
			std::lround(hardwareAeExposure_ * factor),
			hardwareAeExposureMin_, hardwareAeExposureMax_);
		gain = std::clamp<int32_t>(std::lround(targetProduct / exposure),
					  hardwareAeGainMin_, hardwareAeGainMax_);
	} else {
		gain = std::clamp<int32_t>(std::lround(hardwareAeGain_ * factor),
					  hardwareAeGainMin_, hardwareAeGainMax_);
		exposure = std::clamp<int32_t>(std::lround(targetProduct / gain),
					      hardwareAeExposureMin_, hardwareAeExposureMax_);
	}

	if (exposure == hardwareAeExposure_ && gain == hardwareAeGain_)
		return;

	ControlList controls(sensor_->controls());
	controls.set(V4L2_CID_EXPOSURE, exposure);
	controls.set(V4L2_CID_ANALOGUE_GAIN, gain);
	if (!delayedCtrls_->push(controls)) {
		LOG(SimplePipeline, Warning)
			<< "Failed to queue hardware AE sensor controls";
		return;
	}

	if (!frameStartEmitter_)
		sensor_->setControls(&controls);

	hardwareAeExposure_ = exposure;
	hardwareAeGain_ = gain;
}

void SimpleCameraData::processHardwareAwb(FrameBuffer *buffer)
{
	static constexpr unsigned int kUpdateInterval = 8;
	static constexpr unsigned int kSampleStep = 8;
	static constexpr unsigned int kMinimumSamples = 64;
	static constexpr unsigned int kLumaMinimum = 32;
	static constexpr unsigned int kLumaMaximum = 224;
	static constexpr int kNeutralLimit = 48;
	static constexpr double kDeadband = 1.5;
	static constexpr double kAdaptation = 0.25;
	static constexpr double kMinimumStep = 0.95;
	static constexpr double kMaximumStep = 1.05;
	static constexpr int32_t kBalanceMinimum = 512;
	static constexpr int32_t kBalanceMaximum = 2048;

	if (!hardwareAwbEnabled_)
		return;

	if (hardwareAwbFramesUntilUpdate_) {
		--hardwareAwbFramesUntilUpdate_;
		return;
	}
	hardwareAwbFramesUntilUpdate_ = kUpdateInterval;

	Request *request = buffer->request();
	const StreamConfiguration *configuration = nullptr;
	for (const auto &[stream, output] : request->buffers()) {
		if (output == buffer) {
			configuration = &stream->configuration();
			break;
		}
	}

	if (!configuration || configuration->pixelFormat != formats::NV12)
		return;

	const unsigned int width = configuration->size.width;
	const unsigned int height = configuration->size.height;
	const unsigned int stride = configuration->stride;
	if (width < 2 || height < 2 || stride < width ||
	    buffer->planes().size() < 2)
		return;

	std::vector<DmaSyncer> dmaSyncers;
	dmaSyncers.emplace_back(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
	if (buffer->planes()[1].fd.get() != buffer->planes()[0].fd.get())
		dmaSyncers.emplace_back(buffer->planes()[1].fd,
					DmaSyncer::SyncType::Read);
	MappedFrameBuffer mapped(buffer, MappedFrameBuffer::MapFlag::Read);
	const size_t lumaSize = static_cast<size_t>(stride) * height;
	const size_t chromaSize = static_cast<size_t>(stride) * (height / 2);
	if (!mapped.isValid() || mapped.planes().size() < 2 ||
	    mapped.planes()[0].size() < lumaSize ||
	    mapped.planes()[1].size() < chromaSize) {
		LOG(SimplePipeline, Warning)
			<< "Failed to map hardware ISP output for AWB statistics";
		return;
	}

	const Span<uint8_t> &luma = mapped.planes()[0];
	const Span<uint8_t> &chroma = mapped.planes()[1];
	uint64_t lumaSum = 0;
	uint64_t uSum = 0;
	uint64_t vSum = 0;
	uint64_t weightSum = 0;
	unsigned int samples = 0;
	const unsigned int chromaWidth = width / 2;
	const unsigned int chromaHeight = height / 2;

	for (unsigned int y = kSampleStep / 2;
	     y < chromaHeight; y += kSampleStep) {
		const uint8_t *uvRow = chroma.data() +
				       static_cast<size_t>(y) * stride;
		const uint8_t *yRow = luma.data() +
				      static_cast<size_t>(y * 2) * stride;
		for (unsigned int x = kSampleStep / 2;
		     x < chromaWidth; x += kSampleStep) {
			const unsigned int yValue = yRow[x * 2];
			if (yValue < kLumaMinimum || yValue > kLumaMaximum)
				continue;

			const unsigned int u = uvRow[x * 2];
			const unsigned int v = uvRow[x * 2 + 1];
			const int chromaDistance = std::max(std::abs(static_cast<int>(u) - 128),
							    std::abs(static_cast<int>(v) - 128));
			if (chromaDistance > kNeutralLimit)
				continue;

			const unsigned int weight = kNeutralLimit + 1 - chromaDistance;
			lumaSum += yValue * weight;
			uSum += u * weight;
			vSum += v * weight;
			weightSum += weight;
			++samples;
		}
	}

	if (samples < kMinimumSamples || !weightSum)
		return;

	const double meanY = static_cast<double>(lumaSum) / weightSum;
	const double meanU = static_cast<double>(uSum) / weightSum;
	const double meanV = static_cast<double>(vSum) / weightSum;
	LOG(SimplePipeline, Debug)
		<< "Hardware AWB mean YUV " << meanY << "/" << meanU << "/"
		<< meanV << " balance " << hardwareAwbRed_ << "/"
		<< hardwareAwbBlue_;

	if (std::abs(meanU - 128.0) <= kDeadband &&
	    std::abs(meanV - 128.0) <= kDeadband)
		return;

	const double red = meanY + 1.402 * (meanV - 128.0);
	const double green = meanY - 0.344136 * (meanU - 128.0) -
			     0.714136 * (meanV - 128.0);
	const double blue = meanY + 1.772 * (meanU - 128.0);
	if (red <= 1.0 || green <= 1.0 || blue <= 1.0)
		return;

	const double redStep = std::clamp(
		1.0 + (green / red - 1.0) * kAdaptation,
		kMinimumStep, kMaximumStep);
	const double blueStep = std::clamp(
		1.0 + (green / blue - 1.0) * kAdaptation,
		kMinimumStep, kMaximumStep);
	const int32_t nextRed = std::clamp<int32_t>(
		std::lround(hardwareAwbRed_ * redStep),
		kBalanceMinimum, kBalanceMaximum);
	const int32_t nextBlue = std::clamp<int32_t>(
		std::lround(hardwareAwbBlue_ * blueStep),
		kBalanceMinimum, kBalanceMaximum);

	if (nextRed == hardwareAwbRed_ && nextBlue == hardwareAwbBlue_)
		return;

	int ret = setHardwareAwbControls(nextRed, nextBlue);
	if (ret) {
		LOG(SimplePipeline, Warning)
			<< "Failed to update hardware AWB controls; AWB disabled";
		hardwareAwbEnabled_ = false;
		return;
	}

	hardwareAwbRed_ = nextRed;
	hardwareAwbBlue_ = nextBlue;
}

void SimpleCameraData::conversionOutputDone(FrameBuffer *buffer)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();
	processHardwareAe(buffer);
	processHardwareAwb(buffer);

	/* Complete the buffer and the request. */
	Request *request = buffer->request();
	if (pipe->completeBuffer(request, buffer))
		tryCompleteRequest(request);
}

#ifdef HAVE_SOFTWARE_ISP
void SimpleCameraData::ispStatsReady(uint32_t frame, uint32_t bufferId)
{
	auto controls = sensorControls_.find(frame);
	if (controls == sensorControls_.end()) {
		LOG(SimplePipeline, Warning)
			<< "No captured sensor controls for request " << frame;
		swIsp_->processStats(frame, bufferId, delayedCtrls_->get(frame));
		return;
	}

	swIsp_->processStats(frame, bufferId, controls->second);
	sensorControls_.erase(controls);
}

void SimpleCameraData::metadataReady(uint32_t frame, const ControlList &metadata)
{
	SimpleFrameInfo *info = frameInfo_.find(frame);
	if (!info)
		return;

	info->request->_d()->metadata().merge(metadata);
	updateAutoFocus(info->request, metadata);
	info->metadataProcessed = true;
	tryCompleteRequest(info->request);
}

void SimpleCameraData::setSensorControls(const ControlList &sensorControls)
{
	delayedCtrls_->push(sensorControls);
	/*
	 * Directly apply controls now if there is no frameStart signal.
	 *
	 * \todo Applying controls directly not only increases the risk of
	 * applying them to the wrong frame (or across a frame boundary),
	 * but it also bypasses delayedCtrls_, creating AGC regulation issues.
	 * Both problems should be fixed.
	 */
	if (!frameStartEmitter_) {
		ControlList ctrls(sensorControls);
		if (ctrls.contains(V4L2_CID_VBLANK)) {
			ControlList vblank(sensor_->controls());
			vblank.set(V4L2_CID_VBLANK,
				   ctrls.get(V4L2_CID_VBLANK));
			sensor_->setControls(&vblank);
		}
		sensor_->setControls(&ctrls);
	}
}
#endif

/* Retrieve all source pads connected to a sink pad through active routes. */
std::vector<const MediaPad *> SimpleCameraData::routedSourcePads(MediaPad *sink)
{
	MediaEntity *entity = sink->entity();
	std::unique_ptr<V4L2Subdevice> subdev =
		std::make_unique<V4L2Subdevice>(entity);

	int ret = subdev->open();
	if (ret < 0)
		return {};

	V4L2Subdevice::Routing routing = {};
	ret = subdev->getRouting(&routing, V4L2Subdevice::ActiveFormat);
	if (ret < 0)
		return {};

	std::vector<const MediaPad *> pads;

	for (const V4L2Subdevice::Route &route : routing) {
		if (sink->index() != route.sink.pad ||
		    !(route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE))
			continue;

		const MediaPad *pad = entity->getPadByIndex(route.source.pad);
		if (!pad) {
			LOG(SimplePipeline, Warning)
				<< "Entity " << entity->name()
				<< " has invalid route source pad "
				<< route.source.pad;
		}

		pads.push_back(pad);
	}

	return pads;
}

/* -----------------------------------------------------------------------------
 * Camera Configuration
 */

SimpleCameraConfiguration::SimpleCameraConfiguration(Camera *camera,
						     SimpleCameraData *data)
	: CameraConfiguration(), camera_(camera->shared_from_this()),
	  data_(data), pipeConfig_(nullptr)
{
}

namespace {

static Size adjustSize(const Size &requestedSize, const SizeRange &supportedSizes)
{
	ASSERT(supportedSizes.min <= supportedSizes.max);

	if (supportedSizes.min == supportedSizes.max)
		return supportedSizes.max;

	unsigned int hStep = supportedSizes.hStep;
	unsigned int vStep = supportedSizes.vStep;

	if (hStep == 0)
		hStep = supportedSizes.max.width - supportedSizes.min.width;
	if (vStep == 0)
		vStep = supportedSizes.max.height - supportedSizes.min.height;

	Size adjusted = requestedSize.boundedTo(supportedSizes.max)
				.expandedTo(supportedSizes.min);

	return adjusted.shrunkBy(supportedSizes.min)
		.alignedDownTo(hStep, vStep)
		.grownBy(supportedSizes.min);
}

} /* namespace */

CameraConfiguration::Status SimpleCameraConfiguration::validate()
{
	const CameraSensor *sensor = data_->sensor_.get();
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Orientation requestedOrientation = orientation;
	combinedTransform_ = sensor->computeTransform(&orientation);
	if (orientation != requestedOrientation)
		status = Adjusted;

	/* Cap the number of entries to the available streams. */
	if (config_.size() > data_->streams_.size()) {
		config_.resize(data_->streams_.size());
		status = Adjusted;
	}

	/* Find the largest stream sizes. */
	Size maxProcessedStreamSize;
	Size maxRawStreamSize;
	for (const StreamConfiguration &cfg : config_) {
		if (isRaw(cfg))
			maxRawStreamSize.expandTo(cfg.size);
		else
			maxProcessedStreamSize.expandTo(cfg.size);
	}

	LOG(SimplePipeline, Debug)
		<< "Largest processed stream size is " << maxProcessedStreamSize;
	LOG(SimplePipeline, Debug)
		<< "Largest raw stream size is " << maxRawStreamSize;

	/* Cap the number of raw stream configurations */
	unsigned int rawCount = 0;
	PixelFormat requestedRawFormat;
	for (const StreamConfiguration &cfg : config_) {
		if (!isRaw(cfg))
			continue;
		requestedRawFormat = cfg.pixelFormat;
		rawCount++;
	}

	if (rawCount > 1) {
		LOG(SimplePipeline, Error)
			<< "Camera configuration with multiple raw streams not supported";
		return Invalid;
	}

	/*
	 * Find the best configuration for the pipeline using a heuristic.
	 * First select the pixel format based on the raw streams followed by
	 * non-raw streams (which are considered ordered from highest to lowest
	 * priority). Default to the first pipeline configuration if no streams
	 * request a supported pixel format.
	 */
	const std::vector<const SimpleCameraData::Configuration *> *configs =
		&data_->formats_.begin()->second;

	auto rawIter = data_->formats_.find(requestedRawFormat);
	if (rawIter != data_->formats_.end()) {
		configs = &rawIter->second;
	} else {
		for (const StreamConfiguration &cfg : config_) {
			auto it = data_->formats_.find(cfg.pixelFormat);
			if (it != data_->formats_.end()) {
				configs = &it->second;
				break;
			}
		}
	}

	/*
	 * \todo Pick the best sensor output media bus format when the
	 * requested pixel format can be produced from multiple sensor media
	 * bus formats.
	 */

	/*
	 * Then pick, among the possible configuration for the pixel format,
	 * the smallest sensor resolution that can accommodate all streams
	 * without upscaling.
	 */
	const SimpleCameraData::Configuration *maxPipeConfig = nullptr;
	pipeConfig_ = nullptr;

	for (const SimpleCameraData::Configuration *pipeConfig : *configs) {
		const Size &captureSize = pipeConfig->captureSize;
		const Size &maxOutputSize = pipeConfig->outputSizes.max;

		if (maxOutputSize.width >= maxProcessedStreamSize.width &&
		    maxOutputSize.height >= maxProcessedStreamSize.height &&
		    captureSize.width >= maxRawStreamSize.width &&
		    captureSize.height >= maxRawStreamSize.height) {
			if (!pipeConfig_ || captureSize < pipeConfig_->captureSize)
				pipeConfig_ = pipeConfig;
		}

		if (!maxPipeConfig || maxPipeConfig->captureSize < captureSize)
			maxPipeConfig = pipeConfig;
	}

	/* If no configuration was large enough, select the largest one. */
	if (!pipeConfig_)
		pipeConfig_ = maxPipeConfig;

	LOG(SimplePipeline, Debug)
		<< "Picked "
		<< V4L2SubdeviceFormat{ pipeConfig_->code, pipeConfig_->sensorSize, {} }
		<< " -> " << pipeConfig_->captureSize
		<< "-" << pipeConfig_->captureFormat
		<< " for max processed stream size " << maxProcessedStreamSize
		<< " and max raw stream size " << maxRawStreamSize;

	/*
	 * Adjust the requested streams.
	 *
	 * Enable usage of the converter when producing multiple streams, as
	 * the video capture device can't capture to multiple buffers.
	 *
	 * It is possible to produce up to one stream without conversion
	 * (provided the format and size match), at the expense of more complex
	 * buffer handling (including allocation of internal buffers to be used
	 * when a request doesn't contain a buffer for the stream that doesn't
	 * require any conversion, similar to raw capture use cases). This is
	 * left as a future improvement.
	 */
	needConversion_ = config_.size() > 1 + rawCount;

	for (unsigned int i = 0; i < config_.size(); ++i) {
		StreamConfiguration &cfg = config_[i];
		const bool raw = isRaw(cfg);

		/* Adjust the pixel format and size. */
		if (raw) {
			if (cfg.pixelFormat != pipeConfig_->captureFormat ||
			    cfg.size != pipeConfig_->captureSize) {
				cfg.pixelFormat = pipeConfig_->captureFormat;
				cfg.size = pipeConfig_->captureSize;

				LOG(SimplePipeline, Debug)
					<< "Adjusting raw stream to "
					<< cfg.toString();
				status = Adjusted;
			}
		} else {
			auto it = std::find(pipeConfig_->outputFormats.begin(),
					    pipeConfig_->outputFormats.end(),
					    cfg.pixelFormat);
			if (it == pipeConfig_->outputFormats.end())
				it = pipeConfig_->outputFormats.begin();

			PixelFormat pixelFormat = *it;
			if (cfg.pixelFormat != pixelFormat) {
				LOG(SimplePipeline, Debug)
					<< "Adjusting processed pixel format from "
					<< cfg.pixelFormat << " to " << pixelFormat;
				cfg.pixelFormat = pixelFormat;
				status = Adjusted;
			}
		}

		/*
		 * Best effort to fix the color space. If the color space is not set,
		 * set it according to the pixel format, which may not be correct (pixel
		 * formats and color spaces are different things, although somewhat
		 * related) but we don't have a better option at the moment. Then in any
		 * case, perform the standard pixel format based color space adjustment.
		 */
		if (!cfg.colorSpace) {
			const PixelFormatInfo &info = PixelFormatInfo::info(cfg.pixelFormat);
			switch (info.colourEncoding) {
			case PixelFormatInfo::ColourEncodingRGB:
				cfg.colorSpace = ColorSpace::Srgb;
				break;
			case PixelFormatInfo::ColourEncodingYUV:
				cfg.colorSpace = ColorSpace::Sycc;
				break;
			default:
				cfg.colorSpace = ColorSpace::Raw;
			}
			/*
			 * Adjust the assigned color space to make sure everything is OK.
			 * Since this is assigning an unspecified color space rather than
			 * adjusting a requested one, changes here shouldn't set the status
			 * to Adjusted.
			 */
			cfg.colorSpace->adjust(cfg.pixelFormat);
			LOG(SimplePipeline, Debug)
				<< "Unspecified color space set to "
				<< cfg.colorSpace.value().toString();
		} else {
			if (cfg.colorSpace->adjust(cfg.pixelFormat)) {
				LOG(SimplePipeline, Debug)
					<< "Color space adjusted to "
					<< cfg.colorSpace.value().toString();
				status = Adjusted;
			}
		}

		if (!raw && !pipeConfig_->outputSizes.contains(cfg.size)) {
			Size adjustedSize = pipeConfig_->captureSize;
			/*
			 * The converter (when present) may not be able to output
			 * a size identical to its input size. The capture size is thus
			 * not guaranteed to be a valid output size. In such cases, use
			 * the smaller valid output size closest to the requested.
			 */
			if (!pipeConfig_->outputSizes.contains(adjustedSize))
				adjustedSize = adjustSize(cfg.size, pipeConfig_->outputSizes);
			LOG(SimplePipeline, Debug)
				<< "Adjusting size from " << cfg.size
				<< " to " << adjustedSize;
			cfg.size = adjustedSize;
			status = Adjusted;
		}

		/* \todo Create a libcamera core class to group format and size */
		if (cfg.pixelFormat != pipeConfig_->captureFormat ||
		    cfg.size != pipeConfig_->captureSize)
			needConversion_ = true;

		/* Set the stride and frameSize. */
		if (needConversion_ && !raw) {
			if (data_->converter_) {
				std::tie(cfg.stride, cfg.frameSize) =
					data_->converter_->strideAndFrameSize(cfg.pixelFormat,
										 cfg.size);
#ifdef HAVE_SOFTWARE_ISP
			} else if (data_->swIsp_) {
				std::tie(cfg.stride, cfg.frameSize) =
					data_->swIsp_->strideAndFrameSize(cfg.pixelFormat,
									      cfg.size);
#endif
			} else {
				return Invalid;
			}
			if (cfg.stride == 0)
				return Invalid;
		} else {
			V4L2DeviceFormat format;
			format.fourcc = data_->video_->toV4L2PixelFormat(cfg.pixelFormat);
			format.size = cfg.size;

			int ret = data_->video_->tryFormat(&format);
			if (ret < 0)
				return Invalid;

			cfg.stride = format.planes[0].bpl;
			cfg.frameSize = format.planes[0].size;
		}

		const unsigned int bufferCount = cfg.bufferCount;
		if (!bufferCount)
			cfg.bufferCount = kNumBuffersDefault;
		else if (bufferCount > kNumBuffersMax)
			cfg.bufferCount = kNumBuffersMax;

		if (cfg.bufferCount != bufferCount) {
			LOG(SimplePipeline, Debug)
				<< "Adjusting bufferCount from " << bufferCount
				<< " to " << cfg.bufferCount;
			status = Adjusted;
		}
	}

	return status;
}

/* -----------------------------------------------------------------------------
 * Pipeline Handler
 */

SimplePipelineHandler::SimplePipelineHandler(CameraManager *manager)
	: PipelineHandler(manager, kMaxQueuedRequestsDevice),
	  converter_(nullptr)
{
}

std::unique_ptr<CameraConfiguration>
SimplePipelineHandler::generateConfiguration(Camera *camera, Span<const StreamRole> roles)
{
	SimpleCameraData *data = cameraData(camera);
	std::unique_ptr<CameraConfiguration> config =
		std::make_unique<SimpleCameraConfiguration>(camera, data);

	if (roles.empty())
		return config;

	bool processedRequested = false;
	bool rawRequested = false;
	for (const auto &role : roles)
		if (role == StreamRole::Raw) {
			if (rawRequested) {
				LOG(SimplePipeline, Error)
					<< "Can't capture multiple raw streams";
				return nullptr;
			}
			rawRequested = true;
		} else {
			processedRequested = true;
		}

	/* Create the formats maps. */
	std::map<PixelFormat, std::vector<SizeRange>> processedFormats;
	std::map<PixelFormat, std::vector<SizeRange>> rawFormats;

	for (const SimpleCameraData::Configuration &cfg : data->configs_) {
		rawFormats[cfg.captureFormat].push_back(cfg.captureSize);
		for (PixelFormat format : cfg.outputFormats)
			processedFormats[format].push_back(cfg.outputSizes);
	}

	if (processedRequested && processedFormats.empty()) {
		LOG(SimplePipeline, Error)
			<< "Processed stream requested but no corresponding output configuration found";
		return nullptr;
	}
	if (rawRequested && rawFormats.empty()) {
		LOG(SimplePipeline, Error)
			<< "Raw stream requested but no corresponding output configuration found";
		return nullptr;
	}

	auto setUpFormatSizes = [](std::map<PixelFormat, std::vector<SizeRange>> &formats) {
		/* Sort the sizes and merge any consecutive overlapping ranges. */

		for (auto &[format, sizes] : formats) {
			std::sort(sizes.begin(), sizes.end(),
				  [](SizeRange &a, SizeRange &b) {
					  return a.min < b.min;
				  });

			auto cur = sizes.begin();
			auto next = cur;

			while (++next != sizes.end()) {
				if (cur->max.width >= next->min.width &&
				    cur->max.height >= next->min.height)
					cur->max = next->max;
				else if (++cur != next)
					*cur = *next;
			}

			sizes.erase(++cur, sizes.end());
		}
	};
	setUpFormatSizes(processedFormats);
	setUpFormatSizes(rawFormats);

	/*
	 * Create the stream configurations. Take the first entry in the formats
	 * map as the default, for lack of a better option.
	 *
	 * \todo Implement a better way to pick the default format
	 */
	for (StreamRole role : roles) {
		const auto &formats = (role == StreamRole::Raw ? rawFormats : processedFormats);
		StreamConfiguration cfg{ StreamFormats{ formats } };
		cfg.pixelFormat = formats.begin()->first;
		cfg.size = formats.begin()->second[0].max;

		config->addConfiguration(cfg);
	}

	config->validate();

	return config;
}

int SimplePipelineHandler::configure(Camera *camera, CameraConfiguration *c)
{
	SimpleCameraConfiguration *config =
		static_cast<SimpleCameraConfiguration *>(c);
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;
	int ret;

	/*
	 * Configure links on the pipeline and propagate formats from the
	 * sensor to the video node.
	 */
	ret = data->setupLinks();
	if (ret < 0)
		return ret;

	const SimpleCameraData::Configuration *pipeConfig = config->pipeConfig();
	V4L2SubdeviceFormat format{};
	format.code = pipeConfig->code;
	format.size = pipeConfig->sensorSize;

	ret = data->setupFormats(&format, V4L2Subdevice::ActiveFormat,
				 config->combinedTransform());
	if (ret < 0)
		return ret;

	/* Configure the video node, taking into account any Bayer pattern change. */
	V4L2PixelFormat videoFormat;
	if (format.code == pipeConfig->code) {
		videoFormat = video->toV4L2PixelFormat(pipeConfig->captureFormat);
	} else {
		/*
		 * Bayer pattern has changed because of the transform that was applied on
		 * the sensor. Get the V4L2PixelFormat corresponding to the configured Bayer
		 * pattern.
		 */
		BayerFormat cfgBayer = BayerFormat::fromPixelFormat(pipeConfig->captureFormat);
		cfgBayer.order = data->sensor_->bayerOrder(config->combinedTransform());
		videoFormat = cfgBayer.toV4L2PixelFormat();
	}

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = videoFormat;
	captureFormat.size = pipeConfig->captureSize;

	uint32_t requested_bpl = 0;
#ifdef HAVE_SOFTWARE_ISP
	if (data->swIsp_)
		requested_bpl = data->swIsp_->preferredInputStride(videoFormat.toPixelFormat(), pipeConfig->captureSize);
#endif
	captureFormat.planes[0].bpl = requested_bpl;

	ret = video->setFormat(&captureFormat);
	if (ret)
		return ret;

	if (captureFormat.planesCount != 1) {
		LOG(SimplePipeline, Error)
			<< "Planar formats using non-contiguous memory not supported";
		return -EINVAL;
	}

	if (captureFormat.fourcc != videoFormat ||
	    captureFormat.size != pipeConfig->captureSize) {
		LOG(SimplePipeline, Error)
			<< "Unable to configure capture in "
			<< pipeConfig->captureSize << "-" << videoFormat
			<< " (got " << captureFormat << ")";
		return -EINVAL;
	}

	if (requested_bpl && captureFormat.planes[0].bpl != requested_bpl) {
		LOG(SimplePipeline, Info)
			<< "Input buffer stride ignored by the driver. "
			<< "Requested " << requested_bpl
			<< ", got " << captureFormat.planes[0].bpl;
	}

	/* Configure the converter if needed. */
	std::vector<std::reference_wrapper<const StreamConfiguration>> outputCfgs;
	data->useConversion_ = config->needConversion();

	data->rawStream_ = nullptr;
	for (unsigned int i = 0; i < config->size(); ++i) {
		StreamConfiguration &cfg = config->at(i);
		bool rawStream = isRaw(cfg);

		cfg.setStream(&data->streams_[i]);

		if (data->useConversion_ && !rawStream)
			outputCfgs.push_back(cfg);

		if (rawStream)
			data->rawStream_ = &data->streams_[i];
	}

	if (outputCfgs.empty())
		return 0;

	StreamConfiguration inputCfg;
	inputCfg.pixelFormat = videoFormat.toPixelFormat();
	inputCfg.size = pipeConfig->captureSize;
	inputCfg.stride = captureFormat.planes[0].bpl;
	inputCfg.bufferCount = kNumInternalBuffers;

	if (data->converter_)
		return data->converter_->configure(inputCfg, outputCfgs);

#ifdef HAVE_SOFTWARE_ISP
	if (data->swIsp_) {
		ipa::soft::IPAConfigInfo configInfo;
		configInfo.sensorControls = data->sensor_->controls();
		return data->swIsp_->configure(inputCfg, outputCfgs, configInfo);
	}
#endif

	return -EINVAL;
}

int SimplePipelineHandler::exportFrameBuffers(Camera *camera, Stream *stream,
					      std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	SimpleCameraData *data = cameraData(camera);
	unsigned int count = stream->configuration().bufferCount;

	/*
	 * Export buffers on the converter or capture video node, depending on
	 * whether the converter is used or not.
	 */
	if (data->useConversion_ && stream != data->rawStream_) {
		if (data->converter_)
			return data->converter_->exportBuffers(stream, count, buffers);
#ifdef HAVE_SOFTWARE_ISP
		if (data->swIsp_)
			return data->swIsp_->exportBuffers(stream, count, buffers);
#endif
		return -EINVAL;
	}

	return data->video_->exportBuffers(count, buffers);
}

int SimplePipelineHandler::start(Camera *camera,
				 [[maybe_unused]] const ControlList *controls)
{
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;
	V4L2Subdevice *frameStartEmitter = data->frameStartEmitter_;
	int ret;

	const MediaPad *pad = acquirePipeline(data);
	if (pad) {
		LOG(SimplePipeline, Info)
			<< "Failed to acquire pipeline, entity "
			<< pad->entity()->name() << " in use";
		return -EBUSY;
	}

	if (data->useConversion_ && !data->rawStream_) {
		/*
		 * When using the converter allocate a fixed number of internal
		 * buffers.
		 */
		ret = video->allocateBuffers(kNumInternalBuffers,
					     &data->conversionBuffers_);
	} else {
		/*
		 * Otherwise, prepare for using buffers from either the raw stream, if
		 * requested, or the only stream configured.
		 */
		Stream *stream = (data->rawStream_ ? data->rawStream_ : &data->streams_[0]);
		ret = video->importBuffers(stream->configuration().bufferCount);
	}
	if (ret < 0) {
		releasePipeline(data);
		return ret;
	}

	video->bufferReady.connect(data, &SimpleCameraData::imageBufferReady);

	data->delayedCtrls_->reset();
	data->resetHardwareAe();
	data->resetHardwareAwb();
	data->frameStartSequence_ = 0;
	data->frameStartSequences_.clear();
	data->sensorControls_.clear();
	if (frameStartEmitter) {
		ret = frameStartEmitter->setFrameStartEnabled(true);
		if (ret) {
			stop(camera);
			return ret;
		}
		frameStartEmitter->frameStart.connect(data,
						      &SimpleCameraData::frameStart);
	}

	ret = video->streamOn();
	if (ret < 0) {
		stop(camera);
		return ret;
	}

	if (data->useConversion_) {
		if (data->converter_)
			ret = data->converter_->start();
#ifdef HAVE_SOFTWARE_ISP
		else if (data->swIsp_)
			ret = data->swIsp_->start(controls ? *controls : ControlList());
#endif
		else
			ret = 0;

		if (ret < 0) {
			stop(camera);
			return ret;
		}

		/* Queue all internal buffers for capture. */
		if (!data->rawStream_)
			for (std::unique_ptr<FrameBuffer> &buffer : data->conversionBuffers_)
				video->queueBuffer(buffer.get());
	}

	return 0;
}

void SimplePipelineHandler::stopDevice(Camera *camera)
{
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;
	V4L2Subdevice *frameStartEmitter = data->frameStartEmitter_;

	data->stopFlashes();

	if (frameStartEmitter) {
		frameStartEmitter->setFrameStartEnabled(false);
		frameStartEmitter->frameStart.disconnect(data,
							 &SimpleCameraData::frameStart);
	}

	if (data->useConversion_) {
		if (data->converter_)
			data->converter_->stop();
#ifdef HAVE_SOFTWARE_ISP
		else if (data->swIsp_)
			data->swIsp_->stop();
#endif
	}

	video->streamOff();
	video->releaseBuffers();

	video->bufferReady.disconnect(data, &SimpleCameraData::imageBufferReady);

	data->frameInfo_.clear();
	data->clearIncompleteRequests();
	data->frameStartSequences_.clear();
	data->sensorControls_.clear();
	data->conversionBuffers_.clear();

	releasePipeline(data);
}

int SimplePipelineHandler::queueRequestDevice(Camera *camera, Request *request)
{
	SimpleCameraData *data = cameraData(camera);
	int ret;

	ret = data->handleFocusControls(request);
	if (ret < 0)
		return ret;

	ret = data->handleFlashControls(request);
	if (ret < 0)
		return ret;

	std::map<const Stream *, FrameBuffer *> buffers;
	bool metadataRequired = false;

	for (auto &[stream, buffer] : request->buffers()) {
		/*
		 * If conversion is needed, push the buffer to the converter
		 * queue, it will be handed to the converter in the capture
		 * completion handler.
		 */
		if (data->useConversion_ && stream != data->rawStream_) {
			buffers.emplace(stream, buffer);
#ifdef HAVE_SOFTWARE_ISP
			metadataRequired = !!data->swIsp_;
#endif
		} else {
			ret = data->video_->queueBuffer(buffer);
			if (ret < 0) {
				data->stopFlashes();
				return ret;
			}
		}
	}

	data->frameInfo_.create(request, metadataRequired);
	if (data->useConversion_) {
		data->conversionQueue_.push({ request, std::move(buffers) });
#ifdef HAVE_SOFTWARE_ISP
		if (data->swIsp_)
			data->swIsp_->queueRequest(request->sequence(), request->controls());
#endif
	}

	ret = data->queueSingleFlash(request);
	if (ret < 0)
		LOG(SimplePipeline, Error)
			<< "Failed to queue single flash for request "
			<< request->sequence();

	return 0;
}

/* -----------------------------------------------------------------------------
 * Match and Setup
 */

std::vector<MediaEntity *>
SimplePipelineHandler::locateSensors(MediaDevice *media)
{
	std::vector<MediaEntity *> entities;

	/*
	 * Gather all the camera sensor entities based on the function they
	 * expose.
	 */
	for (MediaEntity *entity : media->entities()) {
		if (entity->function() == MEDIA_ENT_F_CAM_SENSOR)
			entities.push_back(entity);
	}

	if (entities.empty())
		return {};

	/*
	 * Sensors can be made of multiple entities. For instance, a raw sensor
	 * can be connected to an ISP, and the combination of both should be
	 * treated as one sensor. To support this, as a crude heuristic, check
	 * the downstream entity from the camera sensor, and if it is an ISP,
	 * use it instead of the sensor.
	 */
	std::vector<MediaEntity *> sensors;

	for (MediaEntity *entity : entities) {
		/*
		 * Locate the downstream entity by following the first link
		 * from a source pad.
		 */
		const MediaLink *link = nullptr;

		for (const MediaPad *pad : entity->pads()) {
			if ((pad->flags() & MEDIA_PAD_FL_SOURCE) &&
			    !pad->links().empty()) {
				link = pad->links()[0];
				break;
			}
		}

		if (!link)
			continue;

		MediaEntity *remote = link->sink()->entity();
		if (remote->function() == MEDIA_ENT_F_PROC_VIDEO_ISP)
			sensors.push_back(remote);
		else
			sensors.push_back(entity);
	}

	/*
	 * Remove duplicates, in case multiple sensors are connected to the
	 * same ISP.
	 */
	std::sort(sensors.begin(), sensors.end());
	auto last = std::unique(sensors.begin(), sensors.end());
	sensors.erase(last, sensors.end());

	return sensors;
}

int SimplePipelineHandler::resetRoutingTable(V4L2Subdevice *subdev)
{
	/* Reset the media entity routing table to its default state. */
	V4L2Subdevice::Routing routing = {};

	int ret = subdev->getRouting(&routing, V4L2Subdevice::TryFormat);
	if (ret)
		return ret;

	ret = subdev->setRouting(&routing, V4L2Subdevice::ActiveFormat);
	if (ret)
		return ret;

	/*
	 * If the routing table is empty we won't be able to meaningfully use
	 * the subdev.
	 */
	if (routing.empty()) {
		LOG(SimplePipeline, Error)
			<< "Default routing table of " << subdev->deviceNode()
			<< " is empty";
		return -EINVAL;
	}

	LOG(SimplePipeline, Debug)
		<< "Routing table of " << subdev->deviceNode()
		<< " reset to " << routing;

	return 0;
}

bool SimplePipelineHandler::matchDevice(std::shared_ptr<MediaDevice> media,
					const SimplePipelineInfo &info,
					DeviceEnumerator *enumerator)
{
	unsigned int numStreams = 1;

	if (info.converterDevice) {
		converterDeviceNode_ = findVideoDevice(info.converterDevice);
		if (converterDeviceNode_.empty()) {
			LOG(SimplePipeline, Error)
				<< "Required converter '" << info.converterDevice
				<< "' not found";
			return false;
		}

		numStreams = 2;
	} else {
		for (const auto &[name, streams] : info.converters) {
			DeviceMatch converterMatch(name);
			converter_ = acquireMediaDevice(enumerator, converterMatch);
			if (converter_) {
				numStreams = streams;
				break;
			}
		}
	}

#ifdef HAVE_SOFTWARE_ISP
	if (info.swIspEnabled) {
		/*
		 * When the software ISP is enabled, the simple pipeline handler
		 * exposes the raw stream, giving a total of two streams. This
		 * is mutually exclusive with the presence of a converter.
		 */
		ASSERT(!converter_);
		numStreams = 2;
	}

	swIspEnabled_ = info.swIspEnabled;
	if (!info.converterDevice) {
		const GlobalConfiguration &configuration = cameraManager()->_d()->configuration();
		for (const ValueNode &entry :
		     configuration.configuration()["pipelines"]["simple"]["supported_devices"]
			     .asList()) {
			auto name = entry["driver"].get<std::string>();
			if (name == info.driver) {
				swIspEnabled_ = entry["software_isp"].get<bool>().value_or(swIspEnabled_);
				LOG(SimplePipeline, Debug)
					<< "Configuration file overrides software ISP for "
					<< info.driver << " to " << swIspEnabled_;
				break;
			}
		}
	}
#else
	swIspEnabled_ = false;
#endif

	/* Locate the sensors. */
	std::vector<MediaEntity *> sensors = locateSensors(media.get());
	if (sensors.empty()) {
		LOG(SimplePipeline, Info) << "No sensor found for " << media->deviceNode();
		return false;
	}

	LOG(SimplePipeline, Debug) << "Sensor found for " << media->deviceNode();

	/*
	 * Create one camera data instance for each sensor and gather all
	 * entities in all pipelines.
	 */
	std::vector<std::unique_ptr<SimpleCameraData>> pipelines;
	std::set<MediaEntity *> entities;

	pipelines.reserve(sensors.size());

	for (MediaEntity *sensor : sensors) {
		const std::set<MediaEntity *> reservedEntities =
			std::string(info.driver) == "qcom-camss" ? entities :
								std::set<MediaEntity *>{};
		std::unique_ptr<SimpleCameraData> data =
			std::make_unique<SimpleCameraData>(this, numStreams, sensor,
						 reservedEntities);
		if (!data->isValid() && !reservedEntities.empty()) {
			LOG(SimplePipeline, Warning)
				<< "No independent pipeline for sensor '"
				<< sensor->name() << "', falling back to shared resources";
			data = std::make_unique<SimpleCameraData>(this, numStreams, sensor);
		}
		if (!data->isValid()) {
			LOG(SimplePipeline, Error)
				<< "No valid pipeline for sensor '"
				<< sensor->name() << "', skipping";
			continue;
		}

		for (SimpleCameraData::Entity &entity : data->entities_)
			entities.insert(entity.entity);

		pipelines.push_back(std::move(data));
	}

	if (entities.empty())
		return false;

	/*
	 * Insert all entities in the global entities list. Create and open
	 * V4L2VideoDevice and V4L2Subdevice instances for the corresponding
	 * entities.
	 */
	for (MediaEntity *entity : entities) {
		std::unique_ptr<V4L2VideoDevice> video;
		std::unique_ptr<V4L2Subdevice> subdev;
		int ret;

		switch (entity->type()) {
		case MediaEntity::Type::V4L2VideoDevice:
			video = std::make_unique<V4L2VideoDevice>(entity);
			ret = video->open();
			if (ret < 0) {
				LOG(SimplePipeline, Error)
					<< "Failed to open " << video->deviceNode()
					<< ": " << strerror(-ret);
				return false;
			}
			break;

		case MediaEntity::Type::V4L2Subdevice:
			subdev = std::make_unique<V4L2Subdevice>(entity);
			ret = subdev->open();
			if (ret < 0) {
				LOG(SimplePipeline, Error)
					<< "Failed to open " << subdev->deviceNode()
					<< ": " << strerror(-ret);
				return false;
			}

			if (subdev->caps().hasStreams()) {
				/*
				 * Reset the routing table to its default state
				 * to make sure entities are enumerated according
				 * to the default routing configuration.
				 */
				ret = resetRoutingTable(subdev.get());
				if (ret) {
					LOG(SimplePipeline, Error)
						<< "Failed to reset routes for "
						<< subdev->deviceNode() << ": "
						<< strerror(-ret);
					return false;
				}
			}

			break;

		default:
			break;
		}

		entities_[entity] = { std::move(video), std::move(subdev), {} };
	}

	/* Initialize each pipeline and register a corresponding camera. */
	bool registered = false;

	for (std::unique_ptr<SimpleCameraData> &data : pipelines) {
		int ret = data->init();
		if (ret < 0)
			continue;

		std::set<Stream *> streams;
		std::transform(data->streams_.begin(), data->streams_.end(),
			       std::inserter(streams, streams.end()),
			       [](Stream &stream) { return &stream; });

		const std::string &id = data->sensor_->id();
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered = true;
	}

	return registered;
}

bool SimplePipelineHandler::match(DeviceEnumerator *enumerator)
{
	std::shared_ptr<MediaDevice> media;

	for (const SimplePipelineInfo &inf : supportedDevices) {
		DeviceMatch dm(inf.driver);
		while ((media = acquireMediaDevice(enumerator, dm))) {
			/*
			 * If match succeeds, return true to let match() be
			 * called again on a new instance of the pipeline
			 * handler. Otherwise keep looping until we do
			 * successfully match one (or run out).
			 */
			if (matchDevice(media, inf, enumerator)) {
				LOG(SimplePipeline, Debug)
					<< "Matched on device: "
					<< media->deviceNode();
				return true;
			}

			/*
			 * \todo We need to clear the list of media devices
			 * that we've already acquired in the event that we
			 * fail to create a camera. This requires a rework of
			 * DeviceEnumerator, or even how we create pipelines
			 * handlers. This is because at the moment acquired
			 * media devices are only released on pipeline handler
			 * deconstruction, and if we release them any earlier
			 * then DeviceEnumerator::search() will keep returning
			 * the same media devices.
			 */
		}
	}

	return false;
}

V4L2VideoDevice *SimplePipelineHandler::video(const MediaEntity *entity)
{
	auto iter = entities_.find(entity);
	if (iter == entities_.end())
		return nullptr;

	return iter->second.video.get();
}

V4L2Subdevice *SimplePipelineHandler::subdev(const MediaEntity *entity)
{
	auto iter = entities_.find(entity);
	if (iter == entities_.end())
		return nullptr;

	return iter->second.subdev.get();
}

/**
 * \brief Acquire all resources needed by the camera pipeline
 * \return nullptr on success, a pointer to the contended pad on error
 */
const MediaPad *SimplePipelineHandler::acquirePipeline(SimpleCameraData *data)
{
	for (const SimpleCameraData::Entity &entity : data->entities_) {
		const EntityData &edata = entities_[entity.entity];

		if (entity.sink) {
			auto iter = edata.owners.find(entity.sink);
			if (iter != edata.owners.end() && iter->second != data)
				return entity.sink;
		}

		if (entity.source) {
			auto iter = edata.owners.find(entity.source);
			if (iter != edata.owners.end() && iter->second != data)
				return entity.source;
		}
	}

	for (const SimpleCameraData::Entity &entity : data->entities_) {
		EntityData &edata = entities_[entity.entity];

		if (entity.sink)
			edata.owners[entity.sink] = data;
		if (entity.source)
			edata.owners[entity.source] = data;
	}

	return nullptr;
}

void SimplePipelineHandler::releasePipeline(SimpleCameraData *data)
{
	for (const SimpleCameraData::Entity &entity : data->entities_) {
		EntityData &edata = entities_[entity.entity];

		if (entity.sink) {
			auto iter = edata.owners.find(entity.sink);
			ASSERT(iter->second == data);
			edata.owners.erase(iter);
		}

		if (entity.source) {
			auto iter = edata.owners.find(entity.source);
			ASSERT(iter->second == data);
			edata.owners.erase(iter);
		}
	}
}

REGISTER_PIPELINE_HANDLER(SimplePipelineHandler, "simple")

} /* namespace libcamera */
