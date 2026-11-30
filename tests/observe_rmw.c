#define _POSIX_C_SOURCE 200809L

#include <dlfcn.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <rmw/rmw.h>

typedef rmw_client_t *(*CreateClient)(
  const rmw_node_t *, const rosidl_service_type_support_t *, const char *, const rmw_qos_profile_t *);
typedef rmw_service_t *(*CreateService)(
  const rmw_node_t *, const rosidl_service_type_support_t *, const char *, const rmw_qos_profile_t *);
typedef rmw_ret_t (*SendRequest)(const rmw_client_t *, const void *, int64_t *);
typedef rmw_ret_t (*TakeRequest)(const rmw_service_t *, rmw_service_info_t *, void *, bool *);
typedef rmw_ret_t (*SendResponse)(const rmw_service_t *, rmw_request_id_t *, void *);
typedef rmw_ret_t (*TakeResponse)(const rmw_client_t *, rmw_service_info_t *, void *, bool *);

/// Resolve the next ELF symbol using the Linux POSIX function-pointer ABI.
static void load_original(const char * name, void * function, size_t function_size)
{
  void * symbol = dlsym(RTLD_NEXT, name);
  if (symbol == NULL || function_size != sizeof(symbol)) {
    fprintf(stderr, "RMW observation cannot resolve %s\n", name);
    exit(EXIT_FAILURE);
  }
  memcpy(function, &symbol, function_size);
}

#define LOAD_ORIGINAL(type) type original; load_original(__func__, &original, sizeof(original))

/// Capture the shared Linux monotonic clock without ROS or simulator clock dependencies.
static int64_t monotonic_ns(void)
{
  struct timespec stamp = {0};
  if (clock_gettime(CLOCK_MONOTONIC, &stamp) != 0) {
    perror("RMW observation monotonic clock");
    exit(EXIT_FAILURE);
  }
  return (int64_t)stamp.tv_sec * INT64_C(1000000000) + stamp.tv_nsec;
}

/// Append a complete event in one write for all threads and processes in the case.
static void append_event(const char * event, size_t length)
{
  const char * path = getenv("DRONE_TEST_RMW_TRACE_PATH");
  if (path == NULL) {
    fputs("RMW observation path is missing\n", stderr);
    exit(EXIT_FAILURE);
  }
  const int descriptor = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
  if (descriptor < 0 || write(descriptor, event, length) != (ssize_t)length) {
    perror("RMW observation write");
    exit(EXIT_FAILURE);
  }
  if (close(descriptor) != 0) {
    perror("RMW observation close");
    exit(EXIT_FAILURE);
  }
}

/// Serialize effective QoS obtained from the middleware endpoint rather than its input defaults.
static void record_qos(
  const char * service, const char * endpoint, rmw_ret_t result, const rmw_qos_profile_t * qos)
{
  char event[1024];
  const int length = snprintf(
    event, sizeof(event),
    "qos\t%" PRId64 "\t%jd\t%s\t%s\t%d\t%zu\t%d\t%d\t%d\n",
    monotonic_ns(), (intmax_t)getpid(), service, endpoint, result, qos->depth,
    qos->history, qos->reliability, qos->durability);
  if (length < 0 || (size_t)length >= sizeof(event)) {
    fputs("RMW observation QoS record too long\n", stderr);
    exit(EXIT_FAILURE);
  }
  append_event(event, (size_t)length);
}

/// Record one completed transaction boundary with the RMW return status.
static void record_call(
  const char * event_name, const char * service, int64_t sequence, rmw_ret_t result,
  const rmw_service_info_t * info, int64_t entered_ns)
{
  char event[1024];
  const int length = snprintf(
    event, sizeof(event),
    "%s\t%" PRId64 "\t%jd\t%s\t%" PRId64 "\t%d\t%" PRId64 "\t%" PRId64 "\t%" PRId64 "\n",
    event_name, monotonic_ns(), (intmax_t)getpid(), service, sequence, result, entered_ns,
    info == NULL ? INT64_C(0) : info->source_timestamp,
    info == NULL ? INT64_C(0) : info->received_timestamp);
  if (length < 0 || (size_t)length >= sizeof(event)) {
    fputs("RMW observation call record too long\n", stderr);
    exit(EXIT_FAILURE);
  }
  append_event(event, (size_t)length);
}

/// Create a normal client and record the selected request-writer and response-reader QoS.
rmw_client_t * rmw_create_client(
  const rmw_node_t * node, const rosidl_service_type_support_t * type_support,
  const char * name, const rmw_qos_profile_t * profile)
{
  LOAD_ORIGINAL(CreateClient);
  rmw_client_t * client = original(node, type_support, name, profile);
  if (client != NULL) {
    rmw_qos_profile_t qos = {0};
    rmw_ret_t result = rmw_client_request_publisher_get_actual_qos(client, &qos);
    record_qos(name, "request_writer", result, &qos);
    memset(&qos, 0, sizeof(qos));
    result = rmw_client_response_subscription_get_actual_qos(client, &qos);
    record_qos(name, "response_reader", result, &qos);
  }
  return client;
}

/// Create a normal service and record the selected request-reader and response-writer QoS.
rmw_service_t * rmw_create_service(
  const rmw_node_t * node, const rosidl_service_type_support_t * type_support,
  const char * name, const rmw_qos_profile_t * profile)
{
  LOAD_ORIGINAL(CreateService);
  rmw_service_t * service = original(node, type_support, name, profile);
  if (service != NULL) {
    rmw_qos_profile_t qos = {0};
    rmw_ret_t result = rmw_service_request_subscription_get_actual_qos(service, &qos);
    record_qos(name, "request_reader", result, &qos);
    memset(&qos, 0, sizeof(qos));
    result = rmw_service_response_publisher_get_actual_qos(service, &qos);
    record_qos(name, "response_writer", result, &qos);
  }
  return service;
}

/// Record request submission to the middleware.
rmw_ret_t rmw_send_request(const rmw_client_t * client, const void * request, int64_t * sequence)
{
  LOAD_ORIGINAL(SendRequest);
  const int64_t entered_ns = monotonic_ns();
  const rmw_ret_t result = original(client, request, sequence);
  record_call(
    "request_sent", client->service_name, result == RMW_RET_OK ? *sequence : 0, result, NULL,
    entered_ns);
  return result;
}

/// Record server request removal from middleware history before callback dispatch.
rmw_ret_t rmw_take_request(
  const rmw_service_t * service, rmw_service_info_t * header, void * request, bool * taken)
{
  LOAD_ORIGINAL(TakeRequest);
  const int64_t entered_ns = monotonic_ns();
  const rmw_ret_t result = original(service, header, request, taken);
  if (result != RMW_RET_OK || *taken) {
    record_call(
      "request_taken", service->service_name, result == RMW_RET_OK ? header->request_id.sequence_number : 0,
      result, result == RMW_RET_OK ? header : NULL, entered_ns);
  }
  return result;
}

/// Record server response submission after application callback or goal admission.
rmw_ret_t rmw_send_response(
  const rmw_service_t * service, rmw_request_id_t * header, void * response)
{
  LOAD_ORIGINAL(SendResponse);
  const int64_t entered_ns = monotonic_ns();
  const rmw_ret_t result = original(service, header, response);
  record_call("response_sent", service->service_name, header->sequence_number, result, NULL, entered_ns);
  return result;
}

/// Record response removal from middleware history before client future completion.
rmw_ret_t rmw_take_response(
  const rmw_client_t * client, rmw_service_info_t * header, void * response, bool * taken)
{
  LOAD_ORIGINAL(TakeResponse);
  const int64_t entered_ns = monotonic_ns();
  const rmw_ret_t result = original(client, header, response, taken);
  if (result != RMW_RET_OK || *taken) {
    record_call(
      "response_taken", client->service_name, result == RMW_RET_OK ? header->request_id.sequence_number : 0,
      result, result == RMW_RET_OK ? header : NULL, entered_ns);
  }
  return result;
}
