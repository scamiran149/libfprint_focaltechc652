#define FP_COMPONENT "focaltech_c652"

#include "drivers_api.h"
#include "focaltech_sift_matcher.h"

#include <cstring>
#include <vector>

#define FOCALTECH_C652_DRIVER_FULLNAME "FocalTech c652"

#define FOCALTECH_C652_CMD_TIMEOUT 1000

#define IMAGE_WIDTH 64
#define IMAGE_HEIGHT 80
#define IMAGE_DATA_LENGTH 10246
#define IMAGE_UPSCALED_W 640
#define IMAGE_UPSCALED_H 800
#define VERIFY_THRESHOLD 13
#define NR_ENROLL_STAGES 5

#define CMD_STATUS_CHECK      0x37
#define CMD_PREPARE_SENSOR    0x80
#define CMD_TRIGGER_CAPTURE   0x82
#define CMD_REQUEST_IMAGE     0x81
#define CMD_WAIT_FINGER       0x80

static const guint8 payload_status_check[] = { 0x01, 0x01, 0x01 };
static const guint8 payload_prepare_sensor[] = { 0x02, 0x01 };
static const guint8 payload_trigger_capture[] = { 0x73, 0x01 };
static const guint8 payload_wait_finger[] = { 0x02 };

struct _FpiDeviceFocaltechC652
{
  FpDevice parent;

  guint8 bulk_in_ep;
  guint8 bulk_out_ep;

  FpiSsm *task_ssm;

  int enroll_stage;
  SiftTemplate *enroll_template;
  std::vector<uint16_t> *capture_buffer;

  void (*capture_done_cb)(FpiDeviceFocaltechC652 *self, const uint16_t *data, int len);
  void (*capture_error_cb)(FpiDeviceFocaltechC652 *self, GError *error);

  void (*finger_off_cb)(FpiDeviceFocaltechC652 *self);
};

G_DECLARE_FINAL_TYPE(FpiDeviceFocaltechC652, fpi_device_focaltech_c652, FPI, DEVICE_FOCALTECH_C652, FpDevice)

extern "C" {
G_DEFINE_TYPE(FpiDeviceFocaltechC652, fpi_device_focaltech_c652, FP_TYPE_DEVICE)
}

static const FpIdEntry id_table[] = {
  { .vid = 0x2808, .pid = 0xc652 },
  { .vid = 0, .pid = 0, .driver_data = 0 },
};

static void dev_enroll(FpDevice *dev);
static void dev_verify(FpDevice *dev);
static void dev_cancel(FpDevice *dev);
static void dev_open(FpDevice *dev);
static void dev_close(FpDevice *dev);

static GBytes *
focaltech_compose_cmd(const guint8 *payload, guint16 len)
{
  GByteArray *array = g_byte_array_new();
  guint8 bcc = 0;
  guint8 len_8 = (guint8)len;

  g_byte_array_append(array, (const guint8[]){ 0x02, 0x00 }, 2);
  g_byte_array_append(array, &len_8, 1);
  g_byte_array_append(array, payload, len);

  bcc ^= len_8;
  for (int i = 0; i < len; i++)
    bcc ^= payload[i];
  g_byte_array_append(array, &bcc, 1);

  return g_byte_array_free_to_bytes(array);
}

static void capture_ssm_run_state(FpiSsm *ssm, FpDevice *dev);
static void finger_detect_ssm_run_state(FpiSsm *ssm, FpDevice *dev);
static void finger_wait_off_ssm_run_state(FpiSsm *ssm, FpDevice *dev);
static void finger_detect_read_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error);
static void finger_wait_off_read_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error);
static void start_finger_detect(FpiDeviceFocaltechC652 *self, void (*cb)(FpiDeviceFocaltechC652 *));
static void start_finger_wait_off(FpiDeviceFocaltechC652 *self, void (*cb)(FpiDeviceFocaltechC652 *));

enum {
  CAPTURE_START,
  CAPTURE_STATUS_CHECK,
  CAPTURE_PREPARE_SENSOR,
  CAPTURE_TRIGGER,
  CAPTURE_REQUEST_IMAGE,
  CAPTURE_PROCESS_IMAGE,
  CAPTURE_DONE,
  CAPTURE_NUM_STATES
};

enum {
  FINGER_DETECT_START,
  FINGER_DETECT_WAIT,
  FINGER_DETECT_NUM_STATES
};

enum {
  FINGER_WAIT_OFF_START,
  FINGER_WAIT_OFF_WAIT,
  FINGER_WAIT_OFF_NUM_STATES
};

/* ────────── Capture SSM callbacks ────────── */

static void
capture_cmd_read_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiSsm *ssm = transfer->ssm;
  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  if (fpi_ssm_get_cur_state(ssm) == CAPTURE_REQUEST_IMAGE)
  {
    FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
    gsize data_len;
    const guint8 *data = g_bytes_get_data(g_bytes_new(transfer->buffer, transfer->actual_length), &data_len);

    guint num_pixels = IMAGE_WIDTH * IMAGE_HEIGHT;
    self->capture_buffer->resize(num_pixels);

    for (int i = 0; i < num_pixels; i++)
    {
      int offset = 4 + i * 2;
      if (offset + 1 < (int)data_len)
        (*self->capture_buffer)[i] = (uint16_t)data[offset] | ((uint16_t)data[offset + 1] << 8);
      else
        (*self->capture_buffer)[i] = 0;
    }

    fpi_ssm_mark_completed(ssm);
  }
  else
  {
    fpi_ssm_next_state(ssm);
  }
}

static void
capture_cmd_write_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  FpiSsm *ssm = transfer->ssm;
  gsize response_len = 7;

  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  if (fpi_ssm_get_cur_state(ssm) == CAPTURE_REQUEST_IMAGE)
    response_len = IMAGE_DATA_LENGTH;

  FpiUsbTransfer *in_transfer = fpi_usb_transfer_new(dev);
  in_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk(in_transfer, self->bulk_in_ep, response_len);
  fpi_usb_transfer_submit(in_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, capture_cmd_read_cb, NULL);
}

static void
capture_ssm_run_state(FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  g_autoptr(GBytes) command = NULL;
  g_autoptr(GByteArray) payload = g_byte_array_new();

  switch (fpi_ssm_get_cur_state(ssm))
  {
    case CAPTURE_START:
      fpi_ssm_next_state(ssm);
      return;
    case CAPTURE_STATUS_CHECK:
      g_byte_array_append(payload, (const guint8[]){ CMD_STATUS_CHECK }, 1);
      g_byte_array_append(payload, payload_status_check, sizeof(payload_status_check));
      break;
    case CAPTURE_PREPARE_SENSOR:
      g_byte_array_append(payload, (const guint8[]){ CMD_PREPARE_SENSOR }, 1);
      g_byte_array_append(payload, payload_prepare_sensor, sizeof(payload_prepare_sensor));
      break;
    case CAPTURE_TRIGGER:
      g_byte_array_append(payload, (const guint8[]){ CMD_TRIGGER_CAPTURE }, 1);
      g_byte_array_append(payload, payload_trigger_capture, sizeof(payload_trigger_capture));
      break;
    case CAPTURE_REQUEST_IMAGE:
      g_byte_array_append(payload, (const guint8[]){ CMD_REQUEST_IMAGE }, 1);
      break;
    case CAPTURE_PROCESS_IMAGE:
    case CAPTURE_DONE:
      fpi_ssm_mark_completed(ssm);
      return;
  }

  command = focaltech_compose_cmd(payload->data, (guint8)payload->len);

  FpiUsbTransfer *out_transfer = fpi_usb_transfer_new(dev);
  out_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk_full(out_transfer, self->bulk_out_ep,
                                   (guint8 *)g_bytes_get_data(command, NULL),
                                   g_bytes_get_size(command), NULL);
  fpi_usb_transfer_submit(out_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, capture_cmd_write_cb, NULL);
}

/* ────────── Capture SSM wrapper ────────── */

static void
capture_ssm_complete(FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->task_ssm = NULL;

  if (error)
  {
    if (self->capture_error_cb)
      self->capture_error_cb(self, error);
    return;
  }

  if (self->capture_done_cb)
    self->capture_done_cb(self, self->capture_buffer->data(), (int)self->capture_buffer->size());
}

static void
start_capture(FpiDeviceFocaltechC652 *self,
              void (*done_cb)(FpiDeviceFocaltechC652 *, const uint16_t *, int),
              void (*err_cb)(FpiDeviceFocaltechC652 *, GError *))
{
  self->capture_done_cb = done_cb;
  self->capture_error_cb = err_cb;
  self->task_ssm = fpi_ssm_new(FP_DEVICE(self), capture_ssm_run_state, CAPTURE_NUM_STATES);
  fpi_ssm_start(self->task_ssm, capture_ssm_complete);
}

/* ────────── Finger detect SSM ────────── */

static void
finger_detect_write_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  FpiSsm *ssm = transfer->ssm;

  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  FpiUsbTransfer *in_transfer = fpi_usb_transfer_new(dev);
  in_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk(in_transfer, self->bulk_in_ep, 7);
  fpi_usb_transfer_submit(in_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, finger_detect_read_cb, NULL);
}

static void
finger_detect_read_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiSsm *ssm = transfer->ssm;
  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  if (transfer->actual_length > 4 && transfer->buffer[4] == 1)
    fpi_ssm_mark_completed(ssm);
  else
    fpi_ssm_jump_to_state_delayed(ssm, FINGER_DETECT_WAIT, 50);
}

static void
finger_detect_ssm_run_state(FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  g_autoptr(GBytes) command = NULL;
  g_autoptr(GByteArray) payload = g_byte_array_new();

  switch (fpi_ssm_get_cur_state(ssm))
  {
    case FINGER_DETECT_START:
      fpi_ssm_next_state_delayed(ssm, 50);
      return;
    case FINGER_DETECT_WAIT:
      g_byte_array_append(payload, (const guint8[]){ CMD_WAIT_FINGER }, 1);
      g_byte_array_append(payload, payload_wait_finger, sizeof(payload_wait_finger));
      break;
  }

  command = focaltech_compose_cmd(payload->data, (guint8)payload->len);

  FpiUsbTransfer *out_transfer = fpi_usb_transfer_new(dev);
  out_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk_full(out_transfer, self->bulk_out_ep,
                                   (guint8 *)g_bytes_get_data(command, NULL),
                                   g_bytes_get_size(command), NULL);
  fpi_usb_transfer_submit(out_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, finger_detect_write_cb, NULL);
}

/* ────────── Finger wait-off SSM ────────── */

static void
finger_wait_off_write_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  FpiSsm *ssm = transfer->ssm;

  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  FpiUsbTransfer *in_transfer = fpi_usb_transfer_new(dev);
  in_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk(in_transfer, self->bulk_in_ep, 7);
  fpi_usb_transfer_submit(in_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, finger_wait_off_read_cb, NULL);
}

static void
finger_wait_off_read_cb(FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiSsm *ssm = transfer->ssm;
  if (error)
  {
    fpi_ssm_mark_failed(ssm, error);
    return;
  }

  if (transfer->actual_length > 4 && transfer->buffer[4] != 1)
    fpi_ssm_mark_completed(ssm);
  else
    fpi_ssm_jump_to_state_delayed(ssm, FINGER_WAIT_OFF_WAIT, 50);
}

static void
finger_wait_off_ssm_run_state(FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  g_autoptr(GBytes) command = NULL;
  g_autoptr(GByteArray) payload = g_byte_array_new();

  switch (fpi_ssm_get_cur_state(ssm))
  {
    case FINGER_WAIT_OFF_START:
      fpi_ssm_next_state_delayed(ssm, 50);
      return;
    case FINGER_WAIT_OFF_WAIT:
      g_byte_array_append(payload, (const guint8[]){ CMD_WAIT_FINGER }, 1);
      g_byte_array_append(payload, payload_wait_finger, sizeof(payload_wait_finger));
      break;
  }

  command = focaltech_compose_cmd(payload->data, (guint8)payload->len);

  FpiUsbTransfer *out_transfer = fpi_usb_transfer_new(dev);
  out_transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk_full(out_transfer, self->bulk_out_ep,
                                   (guint8 *)g_bytes_get_data(command, NULL),
                                   g_bytes_get_size(command), NULL);
  fpi_usb_transfer_submit(out_transfer, FOCALTECH_C652_CMD_TIMEOUT, NULL, finger_wait_off_write_cb, NULL);
}

static void
finger_wait_off_ssm_complete(FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->task_ssm = NULL;

  if (error)
  {
    fp_err("Finger wait-off SSM failed: %s", error->message);
    fpi_device_enroll_complete(dev, NULL, error);
    return;
  }

  fpi_device_report_finger_status(dev, FP_FINGER_STATUS_NONE);

  if (self->finger_off_cb)
    self->finger_off_cb(self);
}

static void
start_finger_wait_off(FpiDeviceFocaltechC652 *self,
                      void (*cb)(FpiDeviceFocaltechC652 *))
{
  self->finger_off_cb = cb;
  self->task_ssm = fpi_ssm_new(FP_DEVICE(self), finger_wait_off_ssm_run_state, FINGER_WAIT_OFF_NUM_STATES);
  fpi_ssm_start(self->task_ssm, finger_wait_off_ssm_complete);
}

/* ────────── Finger detect SSM completion ────────── */

static void
start_finger_detect(FpiDeviceFocaltechC652 *self,
                    void (*cb)(FpiDeviceFocaltechC652 *));

static void
finger_detect_ssm_complete(FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->task_ssm = NULL;

  if (error)
  {
    FpiDeviceAction action = fpi_device_get_current_action(dev);
    if (action == FPI_DEVICE_ACTION_ENROLL)
      fpi_device_enroll_complete(dev, NULL, error);
    else if (action == FPI_DEVICE_ACTION_VERIFY)
      fpi_device_verify_complete(dev, error);
    return;
  }

  fpi_device_report_finger_status(dev, FP_FINGER_STATUS_PRESENT);
  start_capture(self,
    [](FpiDeviceFocaltechC652 *s, const uint16_t *data, int len) {
      /* capture_done_cb — run V3 pipeline */
      cv::Mat img = preprocess_16bit(data, IMAGE_WIDTH, IMAGE_HEIGHT);
      SiftFrame probe = extract_sift(img);

      FpiDeviceAction action = fpi_device_get_current_action(FP_DEVICE(s));

      if (action == FPI_DEVICE_ACTION_ENROLL)
      {
        s->enroll_template->frames.push_back(std::move(probe));
        s->enroll_stage++;

        int total = fp_device_get_nr_enroll_stages(FP_DEVICE(s));

        start_finger_wait_off(s, [](FpiDeviceFocaltechC652 *s2) {
          if (s2->enroll_stage >= total)
          {
            FpPrint *print;
            fpi_device_get_enroll_data(FP_DEVICE(s2), &print);

            std::vector<uint8_t> blob = serialize_template(*s2->enroll_template);
            GVariant *v = g_variant_new_fixed_array(G_VARIANT_TYPE_BYTE, blob.data(), blob.size(), 1);
            g_object_set(print, "fpi-data", v, NULL);
            fpi_print_set_type(print, FPI_PRINT_RAW);

            fpi_device_enroll_progress(FP_DEVICE(s2), s2->enroll_stage, print, NULL);
            fpi_device_enroll_complete(FP_DEVICE(s2), (FpPrint *)g_object_ref(print), NULL);

            delete s2->enroll_template;
            s2->enroll_template = nullptr;
            s2->enroll_stage = 0;
          }
          else
          {
            fpi_device_enroll_progress(FP_DEVICE(s2), s2->enroll_stage, NULL, NULL);
            start_finger_detect(s2, nullptr);
          }
        });
      }
      else if (action == FPI_DEVICE_ACTION_VERIFY)
      {
        FpPrint *enrolled;
        fpi_device_get_verify_data(FP_DEVICE(s), &enrolled);

        SiftTemplate tmpl;
        {
          GVariant *v = NULL;
          g_object_get(enrolled, "fpi-data", &v, NULL);
          if (v)
          {
            gsize vlen;
            const uint8_t *vdata = (const uint8_t *)g_variant_get_fixed_array(v, &vlen, 1);
            tmpl = deserialize_template(vdata, vlen);
            g_variant_unref(v);
          }
        }

        int max_score = 0;
        for (auto &frame : tmpl.frames)
        {
          int score = match_sift(probe, frame);
          if (score > max_score)
            max_score = score;
        }

        FpiMatchResult result = (max_score >= VERIFY_THRESHOLD)
                                  ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL;

        fp_info("Verify: max_score=%d threshold=%d -> %s",
                max_score, VERIFY_THRESHOLD,
                result == FPI_MATCH_SUCCESS ? "MATCH" : "NO_MATCH");

        g_autoptr(FpPrint) report_print = fp_print_new(FP_DEVICE(s));
        fpi_device_verify_report(FP_DEVICE(s), result, report_print, NULL);

        start_finger_wait_off(s, [](FpiDeviceFocaltechC652 *s2) {
          fpi_device_verify_complete(FP_DEVICE(s2), NULL);
        });
      }
    },
    [](FpiDeviceFocaltechC652 *s, GError *error) {
      FpiDeviceAction action = fpi_device_get_current_action(FP_DEVICE(s));
      fp_err("Capture failed: %s", error->message);
      if (action == FPI_DEVICE_ACTION_ENROLL)
        fpi_device_enroll_complete(FP_DEVICE(s), NULL, error);
      else if (action == FPI_DEVICE_ACTION_VERIFY)
        fpi_device_verify_complete(FP_DEVICE(s), error);
    });
}

static void
start_finger_detect(FpiDeviceFocaltechC652 *self,
                    void (*cb)(FpiDeviceFocaltechC652 *))
{
  self->finger_off_cb = cb;
  self->task_ssm = fpi_ssm_new(FP_DEVICE(self), finger_detect_ssm_run_state, FINGER_DETECT_NUM_STATES);
  fpi_ssm_start(self->task_ssm, finger_detect_ssm_complete);
}

/* ────────── Device open / close ────────── */

static void
dev_open(FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->bulk_in_ep = 0x82;
  self->bulk_out_ep = 0x01;
  fpi_device_open_complete(dev, NULL);
}

static void
dev_close(FpDevice *dev)
{
  fpi_device_close_complete(dev, NULL);
}

/* ────────── Enroll ────────── */

static void
dev_enroll(FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->enroll_stage = 0;
  self->enroll_template = new SiftTemplate();
  self->capture_buffer = new std::vector<uint16_t>();
  start_finger_detect(self, nullptr);
}

/* ────────── Verify ────────── */

static void
dev_verify(FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  self->capture_buffer = new std::vector<uint16_t>();
  start_finger_detect(self, nullptr);
}

/* ────────── Identify (stub) ────────── */

static void
dev_identify(FpDevice *dev)
{
  fpi_device_identify_complete(dev, fpi_device_error_new(FP_DEVICE_ERROR_NOT_SUPPORTED));
}

/* ────────── Cancel ────────── */

static void
dev_cancel(FpDevice *dev)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(dev);
  if (self->task_ssm)
  {
    fpi_ssm_cancel_delayed_state_change(self->task_ssm);
    fpi_ssm_mark_failed(self->task_ssm, fpi_device_error_new(FP_DEVICE_ERROR_CANCEL));
  }
}

/* ────────── Init ────────── */

static void
fpi_device_focaltech_c652_init(FpiDeviceFocaltechC652 *self)
{
}

static void
fpi_device_focaltech_c652_finalize(GObject *object)
{
  FpiDeviceFocaltechC652 *self = FPI_DEVICE_FOCALTECH_C652(object);
  delete self->enroll_template;
  delete self->capture_buffer;
  G_OBJECT_CLASS(fpi_device_focaltech_c652_parent_class)->finalize(object);
}

static void
fpi_device_focaltech_c652_class_init(FpiDeviceFocaltechC652Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS(klass);
  GObjectClass *object_class = G_OBJECT_CLASS(klass);

  object_class->finalize = fpi_device_focaltech_c652_finalize;

  dev_class->id = FP_COMPONENT;
  dev_class->full_name = FOCALTECH_C652_DRIVER_FULLNAME;
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->id_table = id_table;
  dev_class->nr_enroll_stages = NR_ENROLL_STAGES;

  dev_class->open = dev_open;
  dev_class->close = dev_close;
  dev_class->enroll = dev_enroll;
  dev_class->verify = dev_verify;
  dev_class->identify = dev_identify;
  dev_class->cancel = dev_cancel;

  fpi_device_class_auto_initialize_features(dev_class);
}