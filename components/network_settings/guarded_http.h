#pragma once
#include "internet_policy.h"
#include "esphome/components/http_request/http_request.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"

namespace esphome::network_settings {
// The ESPHome update entity can be checked directly by API or its own web UI.
// Gate its transport as well as the YAML/UI entry points; no HTTP request is
// made when offline. Local uploads use the independent OTA server.
class GuardedHttp : public http_request::HttpRequestComponent {
 public:
  void bind(InternetPolicy *policy, http_request::HttpRequestComponent *parent) {
    this->policy_ = policy;
    this->parent_ = parent;
    this->set_timeout(parent->get_timeout());
  }

 protected:
  // HttpRequestComponent::perform() gained a trailing uint32_t timeout_ms parameter in
  // ESPHome 2026.11.0. Match the base signature per-version so the override still binds;
  // the request is still delegated to the parent's public start(), whose signature is
  // unchanged, so the per-call timeout_ms is handled by the parent as before.
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 11, 0)
  std::shared_ptr<http_request::HttpContainer> perform(const char *url, const char *method, const std::string &body,
                                                       const std::vector<http_request::Header> &headers,
                                                       const std::vector<std::string> &collect,
                                                       uint32_t timeout_ms) override {
#else
  std::shared_ptr<http_request::HttpContainer> perform(const char *url, const char *method, const std::string &body,
                                                       const std::vector<http_request::Header> &headers,
                                                       const std::vector<std::string> &collect) override {
#endif
    if (!this->policy_->allowed()) {
      ESP_LOGI("network_settings", "Skipping firmware manifest: Use without internet is enabled or not restored yet");
      return nullptr;
    }
    return this->parent_->start(url, method, body, headers, collect);
  }
  InternetPolicy *policy_{nullptr};
  http_request::HttpRequestComponent *parent_{nullptr};
};
}  // namespace esphome::network_settings
