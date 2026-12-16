            shape(details_[k+1],x+15,5,18,18,9);
            for(int i=0;i<4;i++) shape(details_[k+2+i],x+3+i*3,19+i*4,27-i*6,5,1);
        }
    }
    if (flag_active_ && now - flag_since_ >= 5000) flag_active_ = false;
    if (flag_active_) {
        for (auto detail : details_) lv_obj_add_flag(detail, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(mouth_, LV_OBJ_FLAG_HIDDEN);
        shape(eye_left_, 21, -6, 50, 50, 25);
        shape(eye_right_, 32, -1, 40, 40, 20, false);
        static const int runs[][3] = {{78,7,1},{78,8,2},{78,9,2},{78,10,3},{78,11,4},{92,11,1},{78,12,5},{89,12,3},{78,13,5},{86,13,5},{78,14,13},{78,15,12},{78,16,11},{75,17,13},{72,18,16},{69,19,18},{74,20,14},{78,21,11},{78,22,12},{78,23,12},{78,24,5},{86,24,5},{78,25,5},{89,25,3},{78,26,4},{92,26,1},{78,27,3},{78,28,2},{78,29,2},{78,30,1}};
        for (unsigned i=0;i<sizeof(runs)/sizeof(runs[0]);++i)
            shape(flag_runs_[i],runs[i][0],runs[i][1],runs[i][2],1,0);
        return;
    }
    if (sleepy) {
        int z = int(tick%8)/2;
        shape(details_[0],99,3-z,8,2,0);
        shape(details_[1],102,5-z,3,3,0);
        shape(details_[2],99,8-z,8,2,0);
    } else if (waking_) {
        shape(mouth_,59,35,10,12,5);
    } else if ((speaking || notifying || laugh) && local_reaction_ != 3) {
        // Wide cartoon mouth, below eyes; horizontal raster rows.
        const int heights[] = {5,8,12,7,10,6,9};
        int mh = heights[tick%7] + (intense ? 2 : 0);
        int mw = 32;
        for (int row=0; row<mh; ++row) {
            float t = float(row)/float(mh);
            int inset = int(15*t*t);
            shape(mouth_runs_[row],64-mw/2+inset+ (laugh?dx:0),33+row,mw-2*inset,1,0);
        }
        if (local_reaction_ == 1 || intense) {
            for(int i=0;i<4;++i) shape(cheek_runs_[i], (i<2?15+i*6:97+(i-2)*6)+dx,31+(i%2)*2,4,2,1);
        }

    } else if (surprise) {
        shape(mouth_,59,35,10,12,5);
    } else if (think || confused) {
        for(int i=0;i<3;i++) if(int(tick/4%4)>=i) shape(details_[i],53+i*9,40,4,4,2);
    } else if (listening && !happy && !love && !sad && !angry) {
        for(int i=0;i<5;i++) {int mh=3+int((tick+i*3)%8); shape(details_[i],50+i*6,40-mh/2,3,mh,1);}
    } else if (happy) {
        for(int i=0;i<7;++i) shape(mouth_runs_[i],48+i*2,34+i,32-i*4,1,0);
    } else if (love || sad || angry) {
        shape(mouth_,55,39,18,5,2);
        if (!angry) shape(details_[15],57,sad?42:36,14,5,2,false);
    }
}

bool OledDisplay::SetEmotion(const char* emotion) {
    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    if (emotion == nullptr) emotion = "neutral";
    const char* utf8 = noto_emoji_get_utf8(emotion);
    const lv_font_t* emotion_font = lvgl_theme->emoji_font()->font();
    if (utf8 == nullptr) {
        utf8 = material_symbols_get_utf8(emotion);
        emotion_font = lvgl_theme->large_icon_font()->font();
    }
    DisplayLockGuard lock(this);
    const std::string next = emotion ? emotion : "neutral";
    if (next != face_emotion_ && Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
        Application::GetInstance().Schedule([next]() {
            auto& app=Application::GetInstance();
            if(app.GetDeviceState()!=kDeviceStateIdle) return;
            if(next=="happy" || next=="smile") app.PlaySound(Lang::Sounds::OGG_HAPPY);
            else if(next=="laughing" || next=="funny") app.PlaySound(Lang::Sounds::OGG_LAUGH);
            else if(next=="sad" || next=="crying") app.PlaySound(Lang::Sounds::OGG_SAD);
            else if(next=="angry" || next=="annoyed") app.PlaySound(Lang::Sounds::OGG_ANGRY);
            else if(next=="surprised" || next=="shocked") app.PlaySound(Lang::Sounds::OGG_SURPRISED);
            else if(next=="loving" || next=="love" || next=="heart" || next=="kissy") app.PlaySound(Lang::Sounds::OGG_LOVE);
            else if(next=="confused" || next=="embarrassed") app.PlaySound(Lang::Sounds::OGG_CONFUSED);
        });
    }
    face_emotion_ = next;
    if (emotion_label_ == nullptr) {
        return false;
    }
    if (utf8 != nullptr) {
        lv_obj_set_style_text_font(emotion_label_, emotion_font, 0);
        lv_label_set_text(emotion_label_, utf8);
        return true;
    }
    // Neither font has a glyph for this name, so what is shown is the neutral placeholder and
    // not the emotion that was asked for.
    lv_obj_set_style_text_font(emotion_label_, lvgl_theme->emoji_font()->font(), 0);
    lv_label_set_text(emotion_label_, NOTO_EMOJI_NEUTRAL);
    return face_ && (face_emotion_ == "thinking" || face_emotion_ == "confused" || face_emotion_ == "loving" || face_emotion_ == "sleepy");
}

void OledDisplay::SetTheme(Theme* theme) {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(theme);
    auto text_font = lvgl_theme->text_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);
}

void OledDisplay::SetPowerSaveMode(bool on) {
    { DisplayLockGuard lock(this); power_save_ = on; }
    if (panel_) {
        // NVS key names are limited to 15 characters (NVS_KEY_NAME_MAX_SIZE
        // includes the null terminator), so keep the key on a constant that
        // refuses to compile if it ever outgrows the limit.
        static constexpr char kPowerSaveDisplayOffKey[] = "ps_display_off";
        static_assert(sizeof(kPowerSaveDisplayOffKey) <= NVS_KEY_NAME_MAX_SIZE,
                      "NVS key name must fit in 15 characters");
        Settings settings("wifi", false);
        if (settings.GetBool(kPowerSaveDisplayOffKey, false)) {
            esp_lcd_panel_disp_on_off(panel_, !on);
        }
    }
    LvglDisplay::SetPowerSaveMode(on);
}
