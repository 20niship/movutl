local icons = require("icons_fontawesome6")

local filter_text = ""

local BTN_COLS = 2
local BTN_SPACING = 6

-- 「ツール」ウィンドウ本体とShift+Aポップアップの両方から呼ばれるオブジェクト追加ボタン群。何か1つでも確定したらtrueを返す
local function add_entities_ui()
  local confirmed = false
  local avail = imgui.GetContentRegionAvail().x
  local half_w = (avail - (BTN_COLS - 1) * BTN_SPACING) / BTN_COLS
  local col = 0 -- 次に置く列

  -- グループ見出し。次のボタンは新しい行から始める
  local function group(title)
    if col ~= 0 then col = 0 end
    imgui.SeparatorText(title)
  end

  -- 2列に並べ、半分の幅に収まらない名前は1行を丸ごと使う(見切れを防ぐ)。ホバー時に説明をツールチップで出す
  local function tile(icon, label, tip)
    local text = icon .. " " .. label
    -- 全角1文字の送り幅はフォントサイズの約3/4。アイコンと余白の分を足して見積もる
    local chars = select(2, label:gsub("[^\128-\191]", ""))
    local full = (chars * 0.75 + 1.5) * imgui.GetFontSize() > half_w
    if col ~= 0 and not full then imgui.SameLine(0, BTN_SPACING) end
    local clicked = imgui.Button(text, imgui.ImVec2(full and avail or half_w, 0))
    col = full and 0 or (col + 1) % BTN_COLS
    if imgui.IsItemHovered(0) and imgui.BeginTooltip() then
      imgui.Text(tip or label)
      imgui.EndTooltip()
    end
    return clicked
  end

  local function add(icon, label, tip, name, type)
    if tile(icon, label, tip) then
      movutl.add_new_track(name, type, 0, 100)
      confirmed = true
    end
  end

  group("メディア")
  add(icons.ICON_FA_VIDEO, "動画", "動画ファイルのオブジェクトを追加", "movie", movutl.EntityType.EntityType_Movie)
  add(icons.ICON_FA_IMAGE, "画像", "静止画のオブジェクトを追加", "image", movutl.EntityType.EntityType_Image)
  add(icons.ICON_FA_MUSIC, "音声", "音声ファイルのオブジェクトを追加", "sound", movutl.EntityType.EntityType_Audio)
  if movutl.MidiEntt then -- `just build --daw`でビルドした時のみMIDIが有効
    add(icons.ICON_FA_KEYBOARD, "MIDI", "MIDIを追加", "midi", movutl.EntityType.EntityType_Midi)
  end

  group("作画・テキスト・図形")
  add(icons.ICON_FA_PAINTBRUSH, "ペイント", "手描きのペイント(アニメ)を追加", "paint", movutl.EntityType.EntityType_Paint)
  add(icons.ICON_FA_FONT, "テキスト", "文字を表示するオブジェクトを追加", "text", movutl.EntityType.EntityType_3DText)
  if tile(icons.ICON_FA_DRAW_POLYGON, "図形", "図形を追加(種類を選択)") then imgui.OpenPopup("##ADD_SHAPE_POPUP", 0) end
  if imgui.BeginPopup("##ADD_SHAPE_POPUP", 0) then
    local shapes = {
      { "三角形", movutl.ShapeType.ShapeType_Triangle },
      { "四角形", movutl.ShapeType.ShapeType_Rect },
      { "六角形", movutl.ShapeType.ShapeType_Hexagon },
      { "円", movutl.ShapeType.ShapeType_Circle },
      { "カスタムパス", movutl.ShapeType.ShapeType_Custom },
    }
    for _, sh in ipairs(shapes) do
      if imgui.Selectable(sh[1], false, 0, imgui.ImVec2(0, 0)) then
        movutl.add_new_shape_track("shape", 0, 100, sh[2])
        confirmed = true
      end
    end
    imgui.EndPopup()
  end

  group("制御")
  add(icons.ICON_FA_LAYER_GROUP, "グループ", "グループ制御: 下のレイヤーをまとめて移動・拡大する", "group", movutl.EntityType.EntityType_Group)
  add(icons.ICON_FA_VIDEO, "カメラ", "カメラ制御: 対象にしたオブジェクトを3D視点で映す", "camera", movutl.EntityType.EntityType_Camera)
  add(icons.ICON_FA_SHUFFLE, "シーンチェンジ", "シーンチェンジ: 直下のレイヤーの切り替え効果", "scene change", movutl.EntityType.EntityType_SceneChange)
  add(icons.ICON_FA_TV, "画面複製", "フレームバッファ: それまでの描画結果を1枚の画像として扱う", "framebuffer", movutl.EntityType.EntityType_Framebuffer)
  if tile(icons.ICON_FA_MAGNIFYING_GLASS, "カスタム", "カスタムオブジェクトを追加(検索して選択)") then imgui.OpenPopup("##ADD_CUSTOM_OBJECT_POPUP", 0) end
  if imgui.BeginPopup("##ADD_CUSTOM_OBJECT_POPUP", 0) then
    local _, new_text = imgui.InputText("##custom_obj_filter", filter_text, 0)
    filter_text = new_text
    for i, name in ipairs(movutl.list_custom_objects()) do
      if filter_text == "" or string.find(name, filter_text, 1, true) then
        -- 同名オブジェクトでIDが衝突しないよう連番を付ける(PushIDはLuaから1引数で呼べない)
        if imgui.Selectable(name .. "##" .. i, false, 0, imgui.ImVec2(0, 0)) then
          movutl.add_new_custom_object_track(name, 0, 100)
          confirmed = true
        end
      end
    end
    imgui.EndPopup()
  end

  group("参照")
  add(icons.ICON_FA_CLONE, "コンポ", "別のコンポジションの映像を配置する", "compo ref", movutl.EntityType.EntityType_Scene)
  add(icons.ICON_FA_VOLUME_HIGH, "コンポ音声", "別のコンポジションの音声を配置する", "compo audio ref", movutl.EntityType.EntityType_SceneAudio)

  return confirmed
end

movutl.register_window("ツール", {
  update = function(self) add_entities_ui() end,
})

-- 確定時はCloseCurrentPopupで明示的に閉じる。Esc/外側クリックで閉じた場合もBeginPopupがfalseになるためどちらもnilで終了する
movutl.register_command("add_object_menu", "オブジェクト追加メニュー", "オブジェクト追加メニューを表示する", "shift+a", {
  context = "video",
  on_start = function(self)
    imgui.OpenPopup("##add_object_shortcut_menu", 0)
    return "running"
  end,
  tick = function(self)
    imgui.SetNextWindowSize(imgui.ImVec2(300, 0), 0)
    if not imgui.BeginPopup("##add_object_shortcut_menu", 0) then return nil end
    local confirmed = add_entities_ui()
    if confirmed then imgui.CloseCurrentPopup() end
    imgui.EndPopup()
    if confirmed then return nil end
    return "running"
  end,
})
