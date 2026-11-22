#include "pet_dog.h"
#include "config.h"
#include "settings.h"

#include <esp_log.h>
#include <esp_random.h>
#include <cJSON.h>
#include <algorithm>
#include <cmath>

#define TAG "PetDog"

#define SERVO_MIN_DEGREE 0
#define SERVO_MAX_DEGREE 180
#define SERVO_PWM_FREQ   50
#define SERVO_MIN_DUTY   205   // 0.5ms pulse at 50Hz, 13-bit (8191)
#define SERVO_MAX_DUTY   1065  // 2.5ms pulse at 50Hz, 13-bit (8191)

#define STOP_ACTION_BIT  (1 << 0)

static uint32_t AngleToDuty(int angle) {
    int clamped = std::clamp(angle, SERVO_MIN_DEGREE, SERVO_MAX_DEGREE);
    return SERVO_MIN_DUTY + ((SERVO_MAX_DUTY - SERVO_MIN_DUTY) * clamped) / SERVO_MAX_DEGREE;
}

PetDog::PetDog() {
    event_group_ = xEventGroupCreate();
    action_queue_ = xQueueCreate(24, sizeof(DogActionParams));
    LoadSettings();
    InitPwm();

    xTaskCreate(ActionTaskTrampoline, "pet_dog_task", 4096, this, 5, &action_task_handle_);

    // Initial posture on boot
    Stand();
    if (boot_animation_) {
        PetWave();
    }
}

PetDog::~PetDog() {
    if (action_task_handle_) {
        vTaskDelete(action_task_handle_);
    }
    if (action_queue_) {
        vQueueDelete(action_queue_);
    }
    if (event_group_) {
        vEventGroupDelete(event_group_);
    }
}

void PetDog::LoadSettings() {
    Settings trim_settings("dog_trims", false);
    trim_lf_ = trim_settings.GetInt("left_front", 0);
    trim_rf_ = trim_settings.GetInt("right_front", 0);
    trim_lb_ = trim_settings.GetInt("left_back", 0);
    trim_rb_ = trim_settings.GetInt("right_back", 0);
    ESP_LOGI(TAG, "Loaded servo trims: LF=%d, RF=%d, LB=%d, RB=%d",
             trim_lf_, trim_rf_, trim_lb_, trim_rb_);

    Settings dog_settings("petdog", false);
    free_explore_ = dog_settings.GetBool("free_explore", false);
    boot_animation_ = dog_settings.GetBool("boot_animation", true);
    emotion_sync_ = dog_settings.GetBool("emotion_sync", true);
}

void PetDog::InitPwm() {
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_13_BIT,
        .timer_num        = LEDC_TIMER_1,
        .freq_hz          = SERVO_PWM_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK,
        .deconfigure      = false,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    const int gpios[4] = {
        SERVO_RIGHT_BACK_GPIO,  // LEDC_CHANNEL_0 -> GPIO 14
        SERVO_LEFT_FRONT_GPIO,  // LEDC_CHANNEL_1 -> GPIO 17
        SERVO_RIGHT_FRONT_GPIO, // LEDC_CHANNEL_2 -> GPIO 13
        SERVO_LEFT_BACK_GPIO,   // LEDC_CHANNEL_3 -> GPIO 18
    };

    for (int i = 0; i < 4; i++) {
        ledc_channel_config_t ledc_channel = {
            .gpio_num   = gpios[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + i),
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER_1,
            .duty       = 0,
            .hpoint     = 0,
            .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,
            .flags      = { .output_invert = 0 },
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    }
}

// Channel 0: Right Back (GPIO 14) - physically mirrored (180 - angle)
void PetDog::SetRightBackAngle(int angle) {
    cur_rb_ = angle;
    int adjusted = std::clamp(angle + trim_rb_, 0, 180);
    uint32_t duty = AngleToDuty(180 - adjusted);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

// Channel 1: Left Front (GPIO 17) - direct angle
void PetDog::SetLeftFrontAngle(int angle) {
    cur_lf_ = angle;
    int adjusted = std::clamp(angle + trim_lf_, 0, 180);
    uint32_t duty = AngleToDuty(adjusted);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

// Channel 2: Right Front (GPIO 13) - physically mirrored (180 - angle)
void PetDog::SetRightFrontAngle(int angle) {
    cur_rf_ = angle;
    int adjusted = std::clamp(angle + trim_rf_, 0, 180);
    uint32_t duty = AngleToDuty(180 - adjusted);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
}

// Channel 3: Left Back (GPIO 18) - direct angle
void PetDog::SetLeftBackAngle(int angle) {
    cur_lb_ = angle;
    int adjusted = std::clamp(angle + trim_lb_, 0, 180);
    uint32_t duty = AngleToDuty(adjusted);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
}

void PetDog::ReleaseServos() {
    for (int i = 0; i < 4; i++) {
        ledc_stop(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + i), 0);
    }
}

bool PetDog::WaitOrStop(int duration_ms) {
    if (duration_ms <= 0) {
        return (xEventGroupGetBits(event_group_) & STOP_ACTION_BIT) != 0;
    }
    EventBits_t bits = xEventGroupWaitBits(
        event_group_, STOP_ACTION_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(duration_ms));
    return (bits & STOP_ACTION_BIT) != 0;
}

void PetDog::QueueAction(const DogActionParams& params, bool clear_existing) {
    if (clear_existing) {
        xEventGroupSetBits(event_group_, STOP_ACTION_BIT);
        xQueueReset(action_queue_);
    }
    xQueueSend(action_queue_, &params, 0);
}

void PetDog::Stand() {
    QueueAction({DogActionType::kStand, 1, 0, 90, 90, 90, 90, 0, true}, false);
}

void PetDog::Sitdown() {
    QueueAction({DogActionType::kSitdown, 1, 0, 90, 90, 30, 30, 0, true}, false);
}

void PetDog::Sleep() {
    QueueAction({DogActionType::kSleep, 1, 0, 180, 180, 0, 0, 0, false}, false);
}

void PetDog::WalkForward(int steps) {
    QueueAction({DogActionType::kWalkForward, std::max(1, steps), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::WalkBack(int steps) {
    QueueAction({DogActionType::kWalkBack, std::max(1, steps), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::TurnLeft(int steps) {
    QueueAction({DogActionType::kTurnLeft, std::max(1, steps), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::TurnRight(int steps) {
    QueueAction({DogActionType::kTurnRight, std::max(1, steps), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Stretch() {
    QueueAction({DogActionType::kStretch, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Scratching() {
    QueueAction({DogActionType::kScratching, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Swing(int steps, int angle) {
    QueueAction({DogActionType::kSwing, std::clamp(steps, 1, 50), std::clamp(angle, 10, 60), 0, 0, 0, 0, 0, true}, false);
}

void PetDog::PetWave() {
    QueueAction({DogActionType::kPetWave, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Jump() {
    QueueAction({DogActionType::kJump, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Surprised() {
    QueueAction({DogActionType::kSurprised, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Sleepy() {
    QueueAction({DogActionType::kSleepy, 1, 0, 0, 0, 0, 0, 0, false}, false);
}

void PetDog::PlayBow() {
    QueueAction({DogActionType::kPlayBow, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Crying() {
    QueueAction({DogActionType::kCrying, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::AngryStomp() {
    QueueAction({DogActionType::kAngryStomp, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::PushUp(int count) {
    QueueAction({DogActionType::kPushUp, std::clamp(count, 1, 10), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::ActCute() {
    QueueAction({DogActionType::kActCute, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Pee() {
    QueueAction({DogActionType::kPee, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::HeadTilt() {
    QueueAction({DogActionType::kHeadTilt, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Moonwalk(int steps) {
    QueueAction({DogActionType::kMoonwalk, std::clamp(steps, 1, 10), 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Bow() {
    QueueAction({DogActionType::kBow, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::TippyTaps() {
    QueueAction({DogActionType::kTippyTaps, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::PlayDead() {
    QueueAction({DogActionType::kPlayDead, 1, 0, 0, 0, 0, 0, 0, false}, false);
}

void PetDog::ShakeBody() {
    QueueAction({DogActionType::kShakeBody, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Proud() {
    QueueAction({DogActionType::kProud, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Sniff() {
    QueueAction({DogActionType::kSniff, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Yoga() {
    QueueAction({DogActionType::kYoga, 1, 0, 0, 0, 0, 0, 0, true}, false);
}

void PetDog::Stop() {
    xEventGroupSetBits(event_group_, STOP_ACTION_BIT);
    xQueueReset(action_queue_);
    QueueAction({DogActionType::kStand, 1, 0, 90, 90, 90, 90, 0, true}, false);
}

void PetDog::ExecuteRandomAction() {
    static const DogActionType kRandomActions[] = {
        DogActionType::kPetWave,
        DogActionType::kSwing,
        DogActionType::kStretch,
        DogActionType::kScratching,
        DogActionType::kPlayBow,
        DogActionType::kSurprised,
        DogActionType::kJump,
        DogActionType::kPushUp,
        DogActionType::kActCute,
        DogActionType::kPee,
        DogActionType::kHeadTilt,
        DogActionType::kMoonwalk,
        DogActionType::kBow,
        DogActionType::kTippyTaps,
        DogActionType::kShakeBody,
        DogActionType::kProud,
        DogActionType::kSniff,
        DogActionType::kYoga,
    };
    uint32_t idx = esp_random() % (sizeof(kRandomActions) / sizeof(kRandomActions[0]));
    switch (kRandomActions[idx]) {
        case DogActionType::kPetWave:     PetWave(); break;
        case DogActionType::kSwing:       Swing(4, 30); break;
        case DogActionType::kStretch:     Stretch(); break;
        case DogActionType::kScratching:  Scratching(); break;
        case DogActionType::kPlayBow:     PlayBow(); break;
        case DogActionType::kSurprised:   Surprised(); break;
        case DogActionType::kJump:        Jump(); break;
        case DogActionType::kPushUp:      PushUp(3); break;
        case DogActionType::kActCute:     ActCute(); break;
        case DogActionType::kPee:         Pee(); break;
        case DogActionType::kHeadTilt:    HeadTilt(); break;
        case DogActionType::kMoonwalk:    Moonwalk(3); break;
        case DogActionType::kBow:         Bow(); break;
        case DogActionType::kTippyTaps:   TippyTaps(); break;
        case DogActionType::kShakeBody:   ShakeBody(); break;
        case DogActionType::kProud:       Proud(); break;
        case DogActionType::kSniff:       Sniff(); break;
        case DogActionType::kYoga:        Yoga(); break;
        default:                          Swing(4, 30); break;
    }
}

bool PetDog::ExecuteServoSequence(const std::string& sequence_json, std::string& error_msg) {
    cJSON* root = cJSON_Parse(sequence_json.c_str());
    if (!root) {
        error_msg = "Failed to parse JSON sequence";
        return false;
    }

    cJSON* seq_array = root;
    if (cJSON_IsObject(root)) {
        seq_array = cJSON_GetObjectItem(root, "sequence");
    }
    if (!cJSON_IsArray(seq_array)) {
        cJSON_Delete(root);
        error_msg = "Expected a JSON array of keyframes or object with 'sequence' array";
        return false;
    }

    int count = cJSON_GetArraySize(seq_array);
    if (count <= 0 || count > 20) {
        cJSON_Delete(root);
        error_msg = "Sequence length must be between 1 and 20 keyframes";
        return false;
    }

    for (int i = 0; i < count; i++) {
        cJSON* item = cJSON_GetArrayItem(seq_array, i);
        if (!cJSON_IsObject(item)) {
            continue;
        }
        auto get_int = [&](const char* key, int def_val) -> int {
            cJSON* node = cJSON_GetObjectItem(item, key);
            return cJSON_IsNumber(node) ? node->valueint : def_val;
        };

        DogActionParams frame = {};
        frame.type = DogActionType::kCustomKeyframe;
        frame.lf = std::clamp(get_int("lf", 90), 0, 180);
        frame.rf = std::clamp(get_int("rf", 90), 0, 180);
        frame.lb = std::clamp(get_int("lb", 90), 0, 180);
        frame.rb = std::clamp(get_int("rb", 90), 0, 180);
        frame.delay_ms = std::clamp(get_int("d", get_int("delay_ms", 250)), 40, 3000);
        cJSON* hold_node = cJSON_GetObjectItem(item, "hold");
        frame.hold = cJSON_IsBool(hold_node) ? cJSON_IsTrue(hold_node) : true;

        QueueAction(frame, false);
    }

    cJSON_Delete(root);
    return true;
}

bool PetDog::SetTrim(const std::string& servo_type, int trim_value) {
    int clamped = std::clamp(trim_value, -30, 30);
    Settings settings("dog_trims", true);

    if (servo_type == "left_front" || servo_type == "lf") {
        trim_lf_ = clamped;
        settings.SetInt("left_front", clamped);
    } else if (servo_type == "right_front" || servo_type == "rf") {
        trim_rf_ = clamped;
        settings.SetInt("right_front", clamped);
    } else if (servo_type == "left_back" || servo_type == "lb") {
        trim_lb_ = clamped;
        settings.SetInt("left_back", clamped);
    } else if (servo_type == "right_back" || servo_type == "rb") {
        trim_rb_ = clamped;
        settings.SetInt("right_back", clamped);
    } else if (servo_type == "reset" || servo_type == "all") {
        trim_lf_ = trim_rf_ = trim_lb_ = trim_rb_ = 0;
        settings.SetInt("left_front", 0);
        settings.SetInt("right_front", 0);
        settings.SetInt("left_back", 0);
        settings.SetInt("right_back", 0);
    } else {
        return false;
    }

    // Apply immediately in stand posture so user can visually verify calibration
    Stand();
    return true;
}

std::map<std::string, int> PetDog::GetTrims() const {
    return {
        {"left_front", trim_lf_},
        {"right_front", trim_rf_},
        {"left_back", trim_lb_},
        {"right_back", trim_rb_},
    };
}

void PetDog::SetFreeExplore(bool enable) {
    free_explore_ = enable;
    Settings settings("petdog", true);
    settings.SetBool("free_explore", enable);
}

bool PetDog::ToggleFreeExplore() {
    SetFreeExplore(!free_explore_);
    return free_explore_;
}

void PetDog::SetBootAnimation(bool enable) {
    boot_animation_ = enable;
    Settings settings("petdog", true);
    settings.SetBool("boot_animation", enable);
}

bool PetDog::ToggleBootAnimation() {
    SetBootAnimation(!boot_animation_);
    return boot_animation_;
}

void PetDog::SetEmotionSync(bool enable) {
    emotion_sync_ = enable;
    Settings settings("petdog", true);
    settings.SetBool("emotion_sync", enable);
}

bool PetDog::ToggleEmotionSync() {
    SetEmotionSync(!emotion_sync_);
    return emotion_sync_;
}

// 50Hz Cosine Ease-in-out Smooth Motion Engine
bool PetDog::MoveTo(int target_lf, int target_rf, int target_lb, int target_rb, int duration_ms) {
    if (duration_ms <= 0) duration_ms = 20;
    int steps = duration_ms / 20;
    if (steps < 1) steps = 1;

    int start_lf = cur_lf_;
    int start_rf = cur_rf_;
    int start_lb = cur_lb_;
    int start_rb = cur_rb_;

    for (int i = 1; i <= steps; ++i) {
        float progress = static_cast<float>(i) / steps;
        float ease = 0.5f * (1.0f - cosf(progress * 3.14159265f));

        int lf = std::round(start_lf + (target_lf - start_lf) * ease);
        int rf = std::round(start_rf + (target_rf - start_rf) * ease);
        int lb = std::round(start_lb + (target_lb - start_lb) * ease);
        int rb = std::round(start_rb + (target_rb - start_rb) * ease);

        SetLeftFrontAngle(lf);
        SetRightFrontAngle(rf);
        SetLeftBackAngle(lb);
        SetRightBackAngle(rb);

        if (WaitOrStop(20)) {
            return false;
        }
    }
    return true;
}

void PetDog::ActionTaskTrampoline(void* arg) {
    static_cast<PetDog*>(arg)->ActionTaskLoop();
}

void PetDog::ActionTaskLoop() {
    DogActionParams params;
    while (true) {
        if (xQueueReceive(action_queue_, &params, portMAX_DELAY) == pdTRUE) {
            xEventGroupClearBits(event_group_, STOP_ACTION_BIT);
            is_busy_ = true;

            if (action_callback_) {
                action_callback_(params.type);
            }

            switch (params.type) {
                case DogActionType::kStand:
                    RunStand();
                    break;
                case DogActionType::kSitdown:
                    RunSitdown();
                    break;
                case DogActionType::kSleep:
                    RunSleep();
                    break;
                case DogActionType::kWalkForward:
                    RunWalkForward(params.steps);
                    break;
                case DogActionType::kWalkBack:
                    RunWalkBack(params.steps);
                    break;
                case DogActionType::kTurnLeft:
                    RunTurnLeft(params.steps);
                    break;
                case DogActionType::kTurnRight:
                    RunTurnRight(params.steps);
                    break;
                case DogActionType::kStretch:
                    RunStretch();
                    break;
                case DogActionType::kScratching:
                    RunScratching();
                    break;
                case DogActionType::kSwing:
                    RunSwing(params.steps, params.angle);
                    break;
                case DogActionType::kPetWave:
                    RunPetWave();
                    break;
                case DogActionType::kJump:
                    RunJump();
                    break;
                case DogActionType::kSurprised:
                    RunSurprised();
                    break;
                case DogActionType::kSleepy:
                    RunSleepy();
                    break;
                case DogActionType::kPlayBow:
                    RunPlayBow();
                    break;
                case DogActionType::kCrying:
                    RunCrying();
                    break;
                case DogActionType::kAngryStomp:
                    RunAngryStomp();
                    break;
                case DogActionType::kPushUp:
                    RunPushUp(params.steps);
                    break;
                case DogActionType::kActCute:
                    RunActCute();
                    break;
                case DogActionType::kPee:
                    RunPee();
                    break;
                case DogActionType::kHeadTilt:
                    RunHeadTilt();
                    break;
                case DogActionType::kMoonwalk:
                    RunMoonwalk(params.steps);
                    break;
                case DogActionType::kBow:
                    RunBow();
                    break;
                case DogActionType::kTippyTaps:
                    RunTippyTaps();
                    break;
                case DogActionType::kPlayDead:
                    RunPlayDead();
                    break;
                case DogActionType::kShakeBody:
                    RunShakeBody();
                    break;
                case DogActionType::kProud:
                    RunProud();
                    break;
                case DogActionType::kSniff:
                    RunSniff();
                    break;
                case DogActionType::kYoga:
                    RunYoga();
                    break;
                case DogActionType::kCustomKeyframe:
                    SetLeftFrontAngle(params.lf);
                    SetRightFrontAngle(params.rf);
                    SetLeftBackAngle(params.lb);
                    SetRightBackAngle(params.rb);
                    WaitOrStop(params.delay_ms);
                    if (!params.hold) {
                        ReleaseServos();
                    }
                    break;
            }

            is_busy_ = (uxQueueMessagesWaiting(action_queue_) > 0);
            if (!is_busy_ && current_posture_ == DogActionType::kStand &&
                params.type != DogActionType::kStand) {
                if (action_callback_) {
                    action_callback_(DogActionType::kStand);
                }
            }
        }
    }
}

void PetDog::RunStand() {
    if (cur_lf_ != 90 || cur_rf_ != 90 || cur_lb_ != 90 || cur_rb_ != 90) {
        if (!MoveTo(90, 90, 90, 90, 850)) return;
    } else {
        SetLeftFrontAngle(90);
        SetRightFrontAngle(90);
        SetLeftBackAngle(90);
        SetRightBackAngle(90);
    }
    current_posture_ = DogActionType::kStand;
}

void PetDog::RunSitdown() {
    if (!MoveTo(90, 90, 30, 30, 550)) return;
    current_posture_ = DogActionType::kSitdown;
}

void PetDog::RunSleep() {
    if (!MoveTo(180, 180, 0, 0, 800)) return;
    current_posture_ = DogActionType::kSleep;
    // Wait up to 3 seconds then release servo PWM torque to prevent heating and buzzing
    if (!WaitOrStop(3000)) {
        ReleaseServos();
    }
}

// Option A: Silky Smooth Melt into Sleep
void PetDog::RunSleepy() {
    // Stage 1: Slight forward droop / drowsy nod
    if (!MoveTo(112, 112, 90, 90, 500)) return;
    // Stage 2: Rear butt sinks down first
    if (!MoveTo(112, 112, 0, 0, 600)) return;
    // Stage 3: Front legs fold backward and melt flat onto ground
    if (!MoveTo(180, 180, 0, 0, 700)) return;
    current_posture_ = DogActionType::kSleep;
    // Rest for 3 seconds before torque release
    if (WaitOrStop(3000)) return;
    ReleaseServos();
}

// Surprised: 45° outward splay fast drop -> shock freeze -> smooth recovery
void PetDog::RunSurprised() {
    if (!MoveTo(45, 45, 135, 135, 260)) return;
    if (WaitOrStop(1400)) return;
    MoveTo(90, 90, 90, 90, 800);
    current_posture_ = DogActionType::kStand;
}

// Play Bow (嬉笑/邀玩下犬式): Chest low forward (25°), hips tall (95°), wag hips side to side
void PetDog::RunPlayBow() {
    if (!MoveTo(25, 25, 95, 95, 580)) return;
    if (WaitOrStop(250)) return;
    for (int i = 0; i < 3; ++i) {
        if (!MoveTo(25, 25, 68, 115, 300)) return;
        if (!MoveTo(25, 25, 115, 68, 300)) return;
    }
    MoveTo(90, 90, 90, 90, 750);
    current_posture_ = DogActionType::kStand;
}

// Crying (委屈抽泣): Low inward crouch, gentle sobbing tremor, slow rise
void PetDog::RunCrying() {
    if (!MoveTo(130, 130, 25, 25, 550)) return;
    for (int i = 0; i < 4; ++i) {
        if (!MoveTo(118, 118, 35, 35, 180)) return;
        if (!MoveTo(132, 132, 25, 25, 180)) return;
    }
    MoveTo(90, 90, 90, 90, 900);
    current_posture_ = DogActionType::kStand;
}

// Angry Stomp (生气跺脚): Diagonal hind crouch shifts CoM back so front paw lifts cleanly & stomps audibly
void PetDog::RunAngryStomp() {
    if (!MoveTo(90, 90, 90, 90, 350)) return;
    for (int i = 0; i < 3; ++i) {
        // Crouch RB(58°) to tilt CoM back-right, lifting LF(35°) cleanly into the air
        if (!MoveTo(35, 90, 90, 58, 220)) return;
        // Crisp downward stomp back to (90,90,90,90)
        SetLeftFrontAngle(90);
        SetRightFrontAngle(90);
        SetLeftBackAngle(90);
        SetRightBackAngle(90);
        if (WaitOrStop(180)) return;

        // Crouch LB(58°) to tilt CoM back-left, lifting RF(35°) cleanly into the air
        if (!MoveTo(90, 35, 58, 90, 220)) return;
        // Crisp downward stomp back to (90,90,90,90)
        SetLeftFrontAngle(90);
        SetRightFrontAngle(90);
        SetLeftBackAngle(90);
        SetRightBackAngle(90);
        if (WaitOrStop(180)) return;
    }
    current_posture_ = DogActionType::kStand;
}

// Push Up (猛男俯卧撑): Hind legs extended backward as plank toes (138°), front arms press chest down & up
void PetDog::RunPushUp(int count) {
    // Extend hind legs backward into a true inclined plank while front arms lock vertical (85°)
    if (!MoveTo(85, 85, 138, 138, 650)) return;
    if (WaitOrStop(250)) return;

    int reps = std::clamp(count, 1, 10);
    for (int i = 0; i < reps; ++i) {
        // Front arms fold backward (152°, parallel to hind legs -> zero collision, chest drops 53% down)
        if (!MoveTo(152, 152, 142, 142, 550)) return;
        if (WaitOrStop(180)) return;
        // Power press chest back up to straight-arm plank
        if (!MoveTo(85, 85, 138, 138, 600)) return;
        if (WaitOrStop(220)) return;
    }

    // Smooth recovery to neutral stand
    MoveTo(90, 90, 90, 90, 800);
    current_posture_ = DogActionType::kStand;
}

// Act Cute (撒娇求抱抱): Stable low sit -> alternating single-paw begging (other arm supports!) -> puppy bow wiggle
void PetDog::RunActCute() {
    // 1. Sit stably on rear hips (LB=22°, RB=22° keeps CoM safely back)
    if (!MoveTo(90, 90, 22, 22, 600)) return;
    if (WaitOrStop(220)) return;

    // 2. Alternate left/right front paw begging while opposite arm stays vertical (90°) supporting chest
    for (int i = 0; i < 3; ++i) {
        if (!MoveTo(32, 90, 22, 22, 420)) return;
        if (!MoveTo(90, 32, 22, 22, 420)) return;
    }

    // 3. Cute forward pleading crouch + gentle shoulder wiggle
    if (!MoveTo(50, 50, 25, 25, 460)) return;
    if (!MoveTo(40, 60, 25, 25, 320)) return;
    if (!MoveTo(60, 40, 25, 25, 320)) return;
    if (WaitOrStop(250)) return;

    // 4. Smoothly rise back to standing
    MoveTo(90, 90, 90, 90, 800);
    current_posture_ = DogActionType::kStand;
}

// Pee (搞笑翘腿标记领地): Crouch LF(35°) while RF(92°)+LB(88°) form fulcrum -> z_RB = 1.43L high in air!
void PetDog::RunPee() {
    // 1. Pitch CoM forward-left onto LF(35°) so right-rear hip cantilevers high without tipping onto RB
    if (!MoveTo(35, 92, 88, 95, 580)) return;
    if (WaitOrStop(220)) return;

    // 2. Smoothly raise unweighted right hind leg (RB) high backward (172°)
    if (!MoveTo(35, 92, 88, 172, 620)) return;
    if (WaitOrStop(350)) return;

    // 3. Three realistic shakes at the top while 3-leg base stays rock-solid
    for (int i = 0; i < 3; ++i) {
        if (!MoveTo(35, 92, 88, 146, 320)) return;
        if (!MoveTo(35, 92, 88, 172, 320)) return;
    }
    if (WaitOrStop(250)) return;

    // 4. Plant RB down first, then smoothly stand upright
    if (!MoveTo(35, 92, 88, 95, 500)) return;
    MoveTo(90, 90, 90, 90, 580);
    current_posture_ = DogActionType::kStand;
}

// Head Tilt (好奇歪头杀): True lateral body roll — one side stays 90° (1.00L) while other side splays (40°,140° -> 0.64L)
void PetDog::RunHeadTilt() {
    // 1. Drop left side to 0.64L while right side stands tall at 1.00L (~22° left roll, zero yaw twist)
    if (!MoveTo(40, 90, 140, 90, 600)) return;
    if (WaitOrStop(650)) return;

    // 2. Pass cleanly through vertical stand (no leg crosses 90° -> zero foot scrubbing) into right roll
    if (!MoveTo(90, 90, 90, 90, 340)) return;
    if (!MoveTo(90, 40, 90, 140, 600)) return;
    if (WaitOrStop(650)) return;

    // 3. Second smaller inquisitive left tilt
    if (!MoveTo(90, 90, 90, 90, 320)) return;
    if (!MoveTo(50, 90, 130, 90, 480)) return;
    if (WaitOrStop(450)) return;

    // 4. Smoothly return to upright stand
    MoveTo(90, 90, 90, 90, 580);
    current_posture_ = DogActionType::kStand;
}

// Moonwalk (太空步/机械滑步): Proven 3-foot backward diagonal glide paired with robotic chest-to-hip body pop
void PetDog::RunMoonwalk(int steps) {
    if (!MoveTo(90, 90, 90, 90, 500)) return;
    int count = std::clamp(steps, 1, 10);

    for (int s = 0; s < count; ++s) {
        // Half-glide 1: Real backward slide on LF+RB diagonal
        if (!SetWalkStep(90, 135, 135, 90)) return;
        if (!SetWalkStep(45, 135, 135, 45)) return;
        if (!SetWalkStep(45, 90, 90, 45)) return;
        if (!SetWalkStep(90, 90, 90, 90)) return;
        // Robotic wave pop 1 (chest dips & pops back)
        if (!MoveTo(122, 122, 58, 58, 260)) return;
        if (!MoveTo(90, 90, 90, 90, 240)) return;

        // Half-glide 2: Real backward slide on RF+LB diagonal
        if (!SetWalkStep(135, 90, 90, 135)) return;
        if (!SetWalkStep(135, 45, 45, 135)) return;
        if (!SetWalkStep(90, 45, 45, 90)) return;
        if (!SetWalkStep(90, 90, 90, 90)) return;
        // Robotic wave pop 2 (hips dip & pop back)
        if (!MoveTo(58, 58, 122, 122, 260)) return;
        if (!MoveTo(90, 90, 90, 90, 240)) return;
    }

    current_posture_ = DogActionType::kStand;
}

// Bow (恭敬鞠躬/拜年作揖): Deep respectful front bow -> gentle nod twice -> dignified rise
void PetDog::RunBow() {
    // 1. Smoothly fold front legs back to bow chest low (0.47L) while hind legs stay upright (1.00L)
    if (!MoveTo(152, 152, 85, 85, 720)) return;
    if (WaitOrStop(400)) return;

    // 2. Two polite, unhurried nods at the bottom of the bow
    for (int i = 0; i < 2; ++i) {
        if (!MoveTo(132, 132, 85, 85, 380)) return;
        if (!MoveTo(155, 155, 85, 85, 380)) return;
    }
    if (WaitOrStop(350)) return;

    // 3. Dignified, smooth rise back to standing
    MoveTo(90, 90, 90, 90, 850);
    current_posture_ = DogActionType::kStand;
}

// Tippy Taps (兴奋踏步): Non-crossing diagonal paw lifts (90°->52°->90°, paws truly tap!) + explosive mini-hop
void PetDog::RunTippyTaps() {
    if (!MoveTo(90, 90, 90, 90, 350)) return;

    // 1. Alternating diagonal paw lifts: one diagonal holds 90° (1.00L) while other lifts to 52° (0.79L) & taps
    for (int i = 0; i < 4; ++i) {
        if (!MoveTo(90, 52, 52, 90, 180)) return;
        if (!MoveTo(90, 90, 90, 90, 140)) return;
        if (!MoveTo(52, 90, 90, 52, 180)) return;
        if (!MoveTo(90, 90, 90, 90, 140)) return;
    }

    // 2. Settle into crouch then fire full-torque mini-hop
    if (!MoveTo(52, 52, 32, 32, 300)) return;
    if (WaitOrStop(200)) return;
    SetLeftFrontAngle(132);
    SetRightFrontAngle(132);
    SetLeftBackAngle(132);
    SetRightBackAngle(132);
    if (WaitOrStop(380)) return;

    // 3. Smooth landing back to stand
    MoveTo(90, 90, 90, 90, 650);
    current_posture_ = DogActionType::kStand;
}

// Play Dead (中枪装死/碰瓷倒地): Recoil in shock -> true lateral left/right stagger -> collapse flat + final twitch
void PetDog::RunPlayDead() {
    // 1. "Bang!" impact recoil backward with shocked eyes
    if (!MoveTo(60, 60, 120, 120, 260)) return;
    if (WaitOrStop(200)) return;

    // 2. Dramatic true lateral buckle left (0.71L vs 1.00L) -> center -> buckle right (1.00L vs 0.71L)
    if (!MoveTo(45, 90, 135, 90, 420)) return;
    if (!MoveTo(90, 90, 90, 90, 220)) return;
    if (!MoveTo(90, 45, 90, 135, 440)) return;

    // 3. Slow collapse down onto belly
    if (!MoveTo(135, 135, 20, 20, 480)) return;
    if (!MoveTo(180, 180, 0, 0, 620)) return;

    current_posture_ = DogActionType::kSleep;
    if (action_callback_) {
        action_callback_(DogActionType::kSleep);
    }

    // 4. One tiny comic "final leg twitch" while resting flat before going completely limp
    if (WaitOrStop(350)) return;
    if (!MoveTo(180, 180, 0, 28, 200)) return;
    if (!MoveTo(180, 180, 0, 0, 260)) return;

    if (WaitOrStop(2500)) return;
    ReleaseServos();
}

// Shake Body (淋雨甩水/洗完澡抖毛): True alternating left/right body roll (legs stay on one side of 90°, zero slip!)
void PetDog::RunShakeBody() {
    if (!MoveTo(90, 90, 90, 90, 350)) return;

    // Alternating left-side drop (48,90,132,90 -> h_L=0.74L, h_R=1.00L) vs right-side drop (90,48,90,132)
    // Accelerates then naturally damps out; no leg ever crosses 90° so paws stay planted!
    const int durations[] = {260, 220, 210, 230, 270};
    for (int d : durations) {
        if (!MoveTo(48, 90, 132, 90, d)) return;
        if (!MoveTo(90, 48, 90, 132, d)) return;
    }

    // Relaxed settle back to neutral stand
    MoveTo(90, 90, 90, 90, 520);
    current_posture_ = DogActionType::kStand;
}

// Proud (傲娇挺胸/骄傲神气): Low hips (35°) + tall chest (85°) -> sassy shoulder dips -> proud chest puffs
void PetDog::RunProud() {
    // 1. Lift chest proudly skyward (~25° upward pitch) by lowering hips while front legs stand tall
    if (!MoveTo(85, 85, 35, 35, 600)) return;
    if (WaitOrStop(300)) return;

    // 2. Sassy proud shoulder turn/dip left & right ("hmph!")
    if (!MoveTo(52, 95, 35, 35, 500)) return;
    if (WaitOrStop(400)) return;
    if (!MoveTo(95, 52, 35, 35, 520)) return;
    if (WaitOrStop(400)) return;

    // 3. Two proud chest puffs in center
    for (int i = 0; i < 2; ++i) {
        if (!MoveTo(85, 85, 24, 24, 320)) return;
        if (!MoveTo(90, 90, 44, 44, 320)) return;
    }
    if (WaitOrStop(250)) return;

    // 4. Dignified return to neutral stand
    MoveTo(90, 90, 90, 90, 750);
    current_posture_ = DogActionType::kStand;
}

// Sniff (警犬巡逻嗅探/找零食): Nose-low tracking crouch -> clear left/right nose sweep with micro-sniffs -> alert perk
void PetDog::RunSniff() {
    // 1. Fold front legs back (140°, 0.64L) so nose drops overhang-close to ground while hips stay tall (90°)
    if (!MoveTo(140, 140, 90, 90, 600)) return;
    if (WaitOrStop(200)) return;

    // 2. Sweep nose down-left (LF=152°->0.47L, RF=115°->0.91L) and sniff twice
    if (!MoveTo(152, 115, 90, 90, 460)) return;
    if (!MoveTo(140, 115, 90, 90, 200)) return;
    if (!MoveTo(154, 115, 90, 90, 200)) return;

    // 3. Sweep nose down-right (LF=115°->0.91L, RF=152°->0.47L) and sniff twice
    if (!MoveTo(115, 152, 90, 90, 500)) return;
    if (!MoveTo(115, 140, 90, 90, 200)) return;
    if (!MoveTo(115, 154, 90, 90, 200)) return;

    // 4. "Found it!" alert perk-up (chest tall, hips crouched), pause, then settle to stand
    if (!MoveTo(85, 85, 50, 50, 450)) return;
    if (WaitOrStop(380)) return;
    MoveTo(90, 90, 90, 90, 550);
    current_posture_ = DogActionType::kStand;
}

// Yoga (狗狗瑜伽/拜日式拉伸): Downward Dog (18°,95°) -> Standing Plank glide -> Upward Cobra Dog (80°,165°) -> Stand
void PetDog::RunYoga() {
    // 1. Downward Dog: melt chest deep forward (0.31L), hips high (1.00L)
    if (!MoveTo(18, 18, 95, 95, 850)) return;
    if (WaitOrStop(550)) return;

    // 2. Smooth Vinyasa plank glide forward & upward
    if (!MoveTo(90, 90, 125, 125, 800)) return;

    // 3. Upward Cobra Dog: tall chest (0.98L), hind legs stretched far backward (165° -> 0.26L)
    if (!MoveTo(80, 80, 165, 165, 850)) return;
    if (WaitOrStop(650)) return;

    // 4. Zen recovery back to neutral stand
    MoveTo(90, 90, 90, 90, 900);
    current_posture_ = DogActionType::kStand;
}

// Authentic 2.1 / 6.0 40ms-staggered sub-pose helpers:
// Actuating one leg every 40ms keeps 3 feet planted in a static support triangle
// while the 4th leg swings, ensuring reliable forward/backward/turn traction.
bool PetDog::SetWalkStep(int lf, int rf, int lb, int rb) {
    SetLeftFrontAngle(lf);
    if (WaitOrStop(40)) return false;
    SetRightFrontAngle(rf);
    if (WaitOrStop(40)) return false;
    SetLeftBackAngle(lb);
    if (WaitOrStop(40)) return false;
    SetRightBackAngle(rb);
    if (WaitOrStop(40)) return false;
    return true;
}

bool PetDog::SetTurnStep(int rf, int rb, int lf, int lb) {
    SetRightFrontAngle(rf);
    if (WaitOrStop(40)) return false;
    SetRightBackAngle(rb);
    if (WaitOrStop(40)) return false;
    SetLeftFrontAngle(lf);
    if (WaitOrStop(40)) return false;
    SetLeftBackAngle(lb);
    if (WaitOrStop(40)) return false;
    return true;
}

// Authentic 2.1 / 6.0 8-Phase Figure-Eight Diagonal Walk Gaits
void PetDog::RunWalkForward(int steps) {
    if (cur_lf_ != 90 || cur_rf_ != 90 || cur_lb_ != 90 || cur_rb_ != 90 ||
        current_posture_ != DogActionType::kStand) {
        if (!MoveTo(90, 90, 90, 90, 600)) return;
        if (WaitOrStop(80)) return;
    } else {
        SetLeftFrontAngle(90);
        SetRightFrontAngle(90);
        SetLeftBackAngle(90);
        SetRightBackAngle(90);
        if (WaitOrStop(40)) return;
    }

    int count = std::clamp(steps, 1, 100);
    for (int s = 0; s < count; ++s) {
        if (!SetWalkStep(90, 45, 45, 90)) return;
        if (!SetWalkStep(135, 45, 45, 135)) return;
        if (!SetWalkStep(135, 90, 90, 135)) return;
        if (!SetWalkStep(90, 90, 90, 90)) return;
        if (!SetWalkStep(45, 90, 90, 45)) return;
        if (!SetWalkStep(45, 135, 135, 45)) return;
        if (!SetWalkStep(90, 135, 135, 90)) return;
        if (!SetWalkStep(90, 90, 90, 90)) return;
    }
    current_posture_ = DogActionType::kStand;
}

void PetDog::RunWalkBack(int steps) {
    if (cur_lf_ != 90 || cur_rf_ != 90 || cur_lb_ != 90 || cur_rb_ != 90 ||
        current_posture_ != DogActionType::kStand) {
        if (!MoveTo(90, 90, 90, 90, 600)) return;
        if (WaitOrStop(80)) return;
    } else {
        SetLeftFrontAngle(90);
        SetRightFrontAngle(90);
        SetLeftBackAngle(90);
        SetRightBackAngle(90);
        if (WaitOrStop(40)) return;
    }

    int count = std::clamp(steps, 1, 100);
    for (int s = 0; s < count; ++s) {
        if (!SetWalkStep(90, 90, 90, 90)) return;
        if (!SetWalkStep(90, 135, 135, 90)) return;
        if (!SetWalkStep(45, 135, 135, 45)) return;
        if (!SetWalkStep(45, 90, 90, 45)) return;
        if (!SetWalkStep(90, 90, 90, 90)) return;
        if (!SetWalkStep(135, 90, 90, 135)) return;
        if (!SetWalkStep(135, 45, 45, 135)) return;
        if (!SetWalkStep(90, 45, 45, 90)) return;
    }
    if (!MoveTo(90, 90, 90, 90, 450)) return;
    current_posture_ = DogActionType::kStand;
}

void PetDog::RunTurnLeft(int steps) {
    if (cur_lf_ != 90 || cur_rf_ != 90 || cur_lb_ != 90 || cur_rb_ != 90 ||
        current_posture_ != DogActionType::kStand) {
        if (!MoveTo(90, 90, 90, 90, 600)) return;
        if (WaitOrStop(80)) return;
    }
    int count = std::clamp(steps, 1, 100);
    for (int s = 0; s < count; ++s) {
        if (!SetTurnStep(90, 90, 90, 90)) return;
        if (!SetTurnStep(90, 50, 130, 90)) return;
        if (!SetTurnStep(130, 50, 130, 50)) return;
        if (!SetTurnStep(130, 90, 90, 50)) return;
    }
    if (!MoveTo(90, 90, 90, 90, 450)) return;
    current_posture_ = DogActionType::kStand;
}

void PetDog::RunTurnRight(int steps) {
    if (cur_lf_ != 90 || cur_rf_ != 90 || cur_lb_ != 90 || cur_rb_ != 90 ||
        current_posture_ != DogActionType::kStand) {
        if (!MoveTo(90, 90, 90, 90, 600)) return;
        if (WaitOrStop(80)) return;
    }
    int count = std::clamp(steps, 1, 100);
    for (int s = 0; s < count; ++s) {
        if (!SetTurnStep(130, 90, 90, 50)) return;
        if (!SetTurnStep(130, 50, 130, 50)) return;
        if (!SetTurnStep(90, 50, 130, 90)) return;
        if (!SetTurnStep(90, 90, 90, 90)) return;
    }
    if (!MoveTo(90, 90, 90, 90, 450)) return;
    current_posture_ = DogActionType::kStand;
}

void PetDog::RunStretch() {
    RunStand();
    if (WaitOrStop(120)) return;
    // Authentic 2.1 / 6.0 stretch: deep forward paw stretch (10°, 45°) -> full backward leg stretch (135°, 170°)
    if (!MoveTo(10, 10, 45, 45, 850)) return;
    if (WaitOrStop(700)) return;
    if (!MoveTo(135, 135, 170, 170, 950)) return;
    if (WaitOrStop(700)) return;
    RunStand();
}

void PetDog::RunScratching() {
    // Authentic 2.1 / 6.0 scratching: RF(180°)+RB(0°) rest flat on right side while LF(90°) props left shoulder up,
    // freeing LB (left hind leg) in mid-air next to left ear to scratch forward (0°..44°).
    RunStand();
    if (WaitOrStop(100)) return;
    if (!MoveTo(90, 180, 0, 0, 750)) return;
    if (WaitOrStop(350)) return;
    for (int count = 0; count < 5; count++) {
        for (int i = 0; i < 45; i += 4) {
            SetLeftBackAngle(i);
            if (WaitOrStop(15)) return;
        }
        for (int i = 44; i > 0; i -= 4) {
            SetLeftBackAngle(i);
            if (WaitOrStop(22)) return;
        }
    }
    if (WaitOrStop(300)) return;
    RunStand();
}

void PetDog::RunSwing(int steps, int angle) {
    RunStand();
    if (WaitOrStop(80)) return;

    int amp = std::clamp(angle, 10, 60);
    for (int i = 90; i > 90 - amp; i -= 2) {
        SetLeftFrontAngle(i);
        SetRightFrontAngle(i);
        SetLeftBackAngle(i);
        SetRightBackAngle(i);
        if (WaitOrStop(15)) return;
    }
    for (int temp = 0; temp < steps; temp++) {
        for (int i = 90 - amp; i < 90 + amp; i += 2) {
            SetLeftFrontAngle(i);
            SetRightFrontAngle(i);
            SetLeftBackAngle(i);
            SetRightBackAngle(i);
            if (WaitOrStop(15)) return;
        }
        for (int i = 90 + amp; i > 90 - amp; i -= 2) {
            SetLeftFrontAngle(i);
            SetRightFrontAngle(i);
            SetLeftBackAngle(i);
            SetRightBackAngle(i);
            if (WaitOrStop(15)) return;
        }
    }
    RunStand();
}

void PetDog::RunPetWave() {
    RunSitdown();
    // The logical joint convention is 0°=forward, 90°=down, 180°=back.
    // Preserve the legacy right-paw timing and mirror its old backward range forward.
    if (WaitOrStop(150)) return;
    for (int count = 0; count < 4; count++) {
        for (int i = 45; i >= 5; i -= 2) {
            SetRightFrontAngle(i);
            if (WaitOrStop(10)) return;
        }
        for (int i = 5; i <= 45; i += 2) {
            SetRightFrontAngle(i);
            if (WaitOrStop(10)) return;
        }
    }
    RunStand();
}

void PetDog::RunJump() {
    // Authentic 6.0 jump (0x4203b3c8): smooth deep crouch (50,50,30,30) -> full-torque explosive kick to (135,135,135,135)
    if (!MoveTo(50, 50, 30, 30, 500)) return;
    if (WaitOrStop(350)) return;

    SetLeftFrontAngle(135);
    SetRightFrontAngle(135);
    SetLeftBackAngle(135);
    SetRightBackAngle(135);
    if (WaitOrStop(450)) return;

    if (!MoveTo(90, 90, 90, 90, 650)) return;
    current_posture_ = DogActionType::kStand;
}
