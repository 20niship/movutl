-- movutl pygen auto generated bindings
--@meta
--@class movutl
local movutl = {}

---@class ImVec2
---@field x number
---@field y number
imgui.ImVec2= {}

---@class ImVec4
---@field x number
---@field y number
---@field z number
---@field w number
imgui.ImVec4= {}

---@class ImColor
---@field Value ImVec4
imgui.ImColor= {}

---@class AniInterpType
---@field LINEAR number
---@field EaseInQuad number
---@field EaseOutQuad number
---@field EaseInOutQuad number
---@field EaseInCubic number
---@field EaseOutCubic number
---@field EaseInOutCubic number
---@field EaseInSine number
---@field EaseOutSine number
---@field EaseInOutSine number
---@field EaseInQuart number
---@field EaseOutQuart number
---@field EaseInOutQuart number
---@field EaseInQuint number
---@field EaseOutQuint number
---@field EaseInOutQuint number
---@field EaseInExpo number
---@field EaseOutExpo number
---@field EaseInOutExpo number
---@field EaseInCirc number
---@field EaseOutCirc number
---@field EaseInOutCirc number
---@field EaseInBack number
---@field EaseOutBack number
---@field EaseInOutBack number
---@field EaseInElastic number
---@field EaseOutElastic number
---@field EaseInOutElastic number
---@field EaseInBounce number
---@field EaseOutBounce number
---@field EaseInOutBounce number
---@field Custom number
movutl.AniInterpType = {}

---@class BlendType
---@field Blend_Alpha number
---@field Blend_Add number
---@field Blend_Sub number
---@field Blend_Mul number
---@field Blend_Div number
---@field Blend_Screen number
---@field Blend_Overlay number
---@field Blend_Darken number
---@field Blend_Lighten number
---@field Blend_HardLight number
movutl.BlendType = {}

---@class Composition::Flag
---@field setting_dialog number
---@field frame_alpha number
---@field fast_preview number
---@field preprocessing number
---@field hide_output_gui number
---@field nesting number
---@field invert_field_order number
---@field invert_interlace number
movutl.Composition::Flag = {}

---@class EntityType
---@field EntityType_Movie number
---@field EntityType_Audio number
---@field EntityType_Image number
---@field EntityType_3DText number
---@field EntityType_Primitive number
---@field EntityType_Framebuffer number
---@field EntityType_Polygon number
---@field EntityType_Group number
---@field EntityType_Scene number
---@field EntityType_SceneAudio number
---@field EntityType_LayerCopy number
---@field EntityType_Particle number
---@field EntityType_Custom number
---@field EntityType_3DModel number
---@field EntityType_Camera number
---@field EntityType_Effect number
---@field EntityType_Midi number
---@field EntityType_SceneChange number
---@field EntityType_Paint number
movutl.EntityType = {}

---@class ImageFormat
---@field ImageFormatRGB number
---@field ImageFormatRGBA number
---@field ImageFormatGRAYSCALE number
movutl.ImageFormat = {}

---@class SceneChangeType
---@field SceneChangeType_Fade number
---@field SceneChangeType_WipeLR number
---@field SceneChangeType_WipeUD number
---@field SceneChangeType_Circle number
---@field SceneChangeType_Count number
movutl.SceneChangeType = {}

---@class ShapeType
---@field ShapeType_Triangle number
---@field ShapeType_Rect number
---@field ShapeType_Hexagon number
---@field ShapeType_Circle number
---@field ShapeType_Custom number
movutl.ShapeType = {}

---@class TextAlign
---@field TextAlign_LeftTop number
---@field TextAlign_CenterTop number
---@field TextAlign_RightTop number
---@field TextAlign_LeftMiddle number
---@field TextAlign_CenterMiddle number
---@field TextAlign_RightMiddle number
---@field TextAlign_LeftBottom number
---@field TextAlign_CenterBottom number
---@field TextAlign_RightBottom number
movutl.TextAlign = {}

---@class TextDecoration
---@field TextDeco_Plain number
---@field TextDeco_Shadow number
---@field TextDeco_ShadowLight number
---@field TextDeco_Outline number
---@field TextDeco_OutlineThin number
movutl.TextDecoration = {}

---@class AudioEntt
---@field offset_sec_ number
---@field speed number
---@field volume_ number
---@field loop_ boolean
---@field path_ string
movutl.AudioEntt = {}
movutl.AudioEntt.offset_sec_ = 0.0 f
movutl.AudioEntt.speed = 100.0 f
movutl.AudioEntt.volume_ = 100.0 f
movutl.AudioEntt.loop_ = false
movutl.AudioEntt.path_ = ""

---@param name string
---@param path string
---@return Ref<AudioEntt>
function movutl.AudioEntt:Create( name, path, ) end

---@param path string
---@return boolean
function movutl.AudioEntt:load_file( path, ) end

---@return EntityType
function movutl.AudioEntt:getType( ) end

---@return nil
function movutl.AudioEntt:reload_asset( ) end

---@return WaveformData 
function movutl.AudioEntt:waveform( ) end

---@class Camera3D
---@field target_ Vec3
---@field fov_ number
---@field target_layers_ number
movutl.Camera3D = {}
movutl.Camera3D.target_ = Vec3 ( 0 , 0 , 0 )
movutl.Camera3D.fov_ = 45.0 f
movutl.Camera3D.target_layers_ = 0

---@param name string
---@return Ref<Camera3D>
function movutl.Camera3D:Create( name, ) end

---@return EntityType
function movutl.Camera3D:getType( ) end

---@param camera_layer number
---@param layer_i number
---@return boolean
function movutl.Camera3D:affects( camera_layer, layer_i, ) end

---@return GroupXform
function movutl.Camera3D:view_xform( ) end

---@class CompoAudioEntt
---@field start_frame number
---@field speed number
---@field volume_ number
---@field target_comp_guid number
movutl.CompoAudioEntt = {}
movutl.CompoAudioEntt.start_frame = 0
movutl.CompoAudioEntt.speed = 1.0 f
movutl.CompoAudioEntt.volume_ = 100.0 f
movutl.CompoAudioEntt.target_comp_guid = 0

---@return EntityType
function movutl.CompoAudioEntt:getType( ) end

---@class CompoRefEntt
---@field start_frame number
---@field speed number
---@field target_comp_guid number
movutl.CompoRefEntt = {}
movutl.CompoRefEntt.start_frame = 0
movutl.CompoRefEntt.speed = 1.0 f
movutl.CompoRefEntt.target_comp_guid = 0

---@return EntityType
function movutl.CompoRefEntt:getType( ) end

---@class Composition
---@field guid number
---@field flag Flag
---@field framerate number
---@field bg_color number
---@field smooth boolean
---@field fstart number
---@field fend number
---@field audio_sample_rate number
---@field audio_channels number
---@field audio_buf Ref<AudioRingBuffer>
---@field layers table
movutl.Composition = {}
movutl.Composition.guid = 0
movutl.Composition.flag = ( Flag ) 0
movutl.Composition.framerate = 30.0 f
movutl.Composition.bg_color = ( int32_t ) 0xFF000000
movutl.Composition.smooth = false
movutl.Composition.fstart = 0
movutl.Composition.fend = 200
movutl.Composition.audio_sample_rate = 48000
movutl.Composition.audio_channels = 2
movutl.Composition.audio_buf = nil
movutl.Composition.layers = {}

---@param frame number
---@return number
function movutl.Composition:frame_to_sample( frame, ) end

---@param w number
---@param h number
---@return nil
function movutl.Composition:resize( w, h, ) end

---@return string
function movutl.Composition:str( ) end

---@return string
function movutl.Composition:summary( ) end

---@return Composition 
function movutl.Composition:GetActiveComp( ) end

---@param guid number
---@return boolean
function movutl.Composition:PushRenderGuard( guid, ) end

---@param guid number
---@return nil
function movutl.Composition:PopRenderGuard( guid, ) end

---@return number
function movutl.Composition:insertable_layer_index( ) end

---@param entt Ref<Entity>
---@param layer number
---@return nil
function movutl.Composition:insert_entity( entt, layer, ) end

---@return table
function movutl.Composition:get_all_entities( ) end

---@param transparent_bg boolean
---@return Ref<Image>
function movutl.Composition:render_current_frame_main_thread( transparent_bg, ) end

---@return nil
function movutl.Composition:invalidate_cache_all( ) end

---@param f0 number
---@param f1 number
---@return nil
function movutl.Composition:invalidate_cache_range( f0, f1, ) end

---@return number
function movutl.Composition:get_frame( ) end

---@param f number
---@return nil
function movutl.Composition:set_frame( f, ) end

---@class EntityInfo
---@field flag EntityType
---@field framerate number
---@field nframes number
---@field format ImageFormat
---@field width number
---@field height number
---@field audio_n number
---@field audio_sample_rate number
---@field audio_channels number
---@field audio_format_size number
movutl.EntityInfo = {}
movutl.EntityInfo.flag = EntityType_Movie
movutl.EntityInfo.framerate = 30
movutl.EntityInfo.nframes = 0
movutl.EntityInfo.format = ImageFormatRGB
movutl.EntityInfo.width = 0
movutl.EntityInfo.height = 0
movutl.EntityInfo.audio_n = 0
movutl.EntityInfo.audio_sample_rate = 0
movutl.EntityInfo.audio_channels = 0
movutl.EntityInfo.audio_format_size = 0

---@return string
function movutl.EntityInfo:str( ) end

---@class FramebufferEntt
---@field clear_original_ boolean
movutl.FramebufferEntt = {}
movutl.FramebufferEntt.clear_original_ = false

---@param name string
---@return Ref<FramebufferEntt>
function movutl.FramebufferEntt:Create( name, ) end

---@return EntityType
function movutl.FramebufferEntt:getType( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.FramebufferEntt:source_size( size, origin_offset, ) end

---@return Ref<Image> 
function movutl.FramebufferEntt:captured_image( ) end

---@class GroupEntt
---@field target_layers_ number
movutl.GroupEntt = {}
movutl.GroupEntt.target_layers_ = 0

---@param name string
---@return Ref<GroupEntt>
function movutl.GroupEntt:Create( name, ) end

---@return EntityType
function movutl.GroupEntt:getType( ) end

---@return GroupXform
function movutl.GroupEntt:local_xform( ) end

---@param group_layer number
---@param layer_i number
---@return boolean
function movutl.GroupEntt:affects( group_layer, layer_i, ) end

---@class Image
---@field width number
---@field height number
---@field dirty_ number
---@field has_alpha boolean
---@field fmt ImageFormat
---@field path string
movutl.Image = {}
movutl.Image.width = 0
movutl.Image.height = 0
movutl.Image.dirty_ = 1
movutl.Image.has_alpha = true
movutl.Image.fmt = ImageFormatRGBA
movutl.Image.path = ""

---@return nil
function movutl.Image:dirty( ) end

---@return number
function movutl.Image:get_dirty( ) end

---@return Vec4b 
function movutl.Image:data( ) end

---@param x size_t
---@param y size_t
---@param rgb Vec3b 
---@return nil
function movutl.Image:set_rgb( x, y, rgb, ) end

---@param x size_t
---@param y size_t
---@param rgba Vec4b 
---@return nil
function movutl.Image:set_rgba( x, y, rgba, ) end

---@return size_t
function movutl.Image:size( ) end

---@return size_t
function movutl.Image:size_in_bytes( ) end

---@return nil
function movutl.Image:reset( ) end

---@param v number
---@return nil
function movutl.Image:fill( v, ) end

---@param c Vec4b 
---@return nil
function movutl.Image:fill_rgba( c, ) end

---@param border_color Vec4b 
---@param border_width number
---@return nil
function movutl.Image:outline( border_color, border_width, ) end

---@param x size_t
---@param y size_t
---@return Vec4b
function movutl.Image:rgba( x, y, ) end

---@param name string
---@return nil
function movutl.Image:imshow( name, ) end

---@return boolean
function movutl.Image:empty( ) end

---@return number
function movutl.Image:channels( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.Image:source_size( size, origin_offset, ) end

---@return EntityType
function movutl.Image:getType( ) end

---@param path string
---@return boolean
function movutl.Image:load_file( path, ) end

---@return nil
function movutl.Image:reload_asset( ) end

---@class MidiEntt
---@field instrument_plugin_id_ string
movutl.MidiEntt = {}
movutl.MidiEntt.instrument_plugin_id_ = ""

---@param name string
---@return Ref<MidiEntt>
function movutl.MidiEntt:Create( name, ) end

---@param pluginId std::string 
---@return boolean
function movutl.MidiEntt:assign_instrument( pluginId, ) end

---@return number
function movutl.MidiEntt:instrument_instance_id( ) end

---@return table
function movutl.MidiEntt:notes( ) end

---@return EntityType
function movutl.MidiEntt:getType( ) end

---@class MidiNote
---@field pitch number
---@field velocity number
---@field start_sample number
---@field dur_samples number
movutl.MidiNote = {}
movutl.MidiNote.pitch = 60
movutl.MidiNote.velocity = 100
movutl.MidiNote.start_sample = 0
movutl.MidiNote.dur_samples = 0

---@class Movie
---@field start_frame_ number
---@field speed number
---@field loop_ boolean
---@field with_alpha_ boolean
---@field path_ string
movutl.Movie = {}
movutl.Movie.start_frame_ = 0
movutl.Movie.speed = 100.0
movutl.Movie.loop_ = false
movutl.Movie.with_alpha_ = false
movutl.Movie.path_ = ""

---@param name string
---@param path string
---@return Ref<Movie>
function movutl.Movie:Create( name, path, ) end

---@param path string
---@return boolean
function movutl.Movie:load_file( path, ) end

---@return EntityType
function movutl.Movie:getType( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.Movie:source_size( size, origin_offset, ) end

---@return nil
function movutl.Movie:reload_asset( ) end

---@class PaintEntt
---@field path_ string
---@field start_frame_ number
movutl.PaintEntt = {}
movutl.PaintEntt.path_ = ""
movutl.PaintEntt.start_frame_ = 0

---@param name string
---@return number
function movutl.PaintEntt:Create( name, ) end

---@param w number
---@param h number
---@param frames number
---@return nil
function movutl.PaintEntt:new_document( w, h, frames, ) end

---@param project string
---@return boolean
function movutl.PaintEntt:save_document( project, ) end

---@return boolean
function movutl.PaintEntt:unsaved( ) end

---@return boolean
function movutl.PaintEntt:poll_changed( ) end

---@param comp_frame number
---@param comp_fps number
---@return number
function movutl.PaintEntt:paint_frame( comp_frame, comp_fps, ) end

---@param paint_frame number
---@param comp_fps number
---@return number
function movutl.PaintEntt:comp_frame( paint_frame, comp_fps, ) end

---@return EntityType
function movutl.PaintEntt:getType( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.PaintEntt:source_size( size, origin_offset, ) end

---@class Placement
---@field x number
---@field x number
---@field x number
---@field anchor_x number
---@field anchor_x number
---@field anchor_x number
---@field scale_x number
---@field scale_x number
---@field scale_x number
---@field aspect number
---@field rot_x number
---@field rot_x number
---@field rot_x number
---@field rot_x number
---@field rot_x number
---@field alpha number
---@field blend BlendType
movutl.Placement = {}
movutl.Placement.x = 0
movutl.Placement.x = y
movutl.Placement.x = 0
movutl.Placement.anchor_x = 0
movutl.Placement.anchor_x = anchor_y
movutl.Placement.anchor_x = 0
movutl.Placement.scale_x = 1
movutl.Placement.scale_x = scale_y
movutl.Placement.scale_x = 1
movutl.Placement.aspect = 0
movutl.Placement.rot_x = 0
movutl.Placement.rot_x = rot_y
movutl.Placement.rot_x = 0
movutl.Placement.rot_x = rot_z
movutl.Placement.rot_x = 0
movutl.Placement.alpha = 1.0 f
movutl.Placement.blend = Blend_Alpha

---@class Project
---@field path string
---@field output_path string
---@field entities table
---@field compos_ table
---@field main_comp_idx number
movutl.Project = {}
movutl.Project.path = ""
movutl.Project.output_path = ""
movutl.Project.entities = {}
movutl.Project.compos_ = {}
movutl.Project.main_comp_idx = 0

---@param width number
---@param height number
---@param fps number
---@return nil
function movutl.Project:New( width, height, fps, ) end

---@param path string
---@return boolean
function movutl.Project:Save( path, ) end

---@param path string
---@return boolean
function movutl.Project:Load( path, ) end

---@param e Ref<Entity> 
---@return nil
function movutl.Project:AddEntity( e, ) end

---@return number
function movutl.Project:NextEntityGuid( ) end

---@param name string
---@param width number
---@param height number
---@param fps number
---@return Composition 
function movutl.Project:AddComposition( name, width, height, fps, ) end

---@return [ [ deprecated ] ] Composition 
function movutl.Project:get_main_comp( ) end

---@return Composition 
function movutl.Project:GetActiveCompo( ) end

---@param idx number
---@return nil
function movutl.Project:SetActiveCompo( idx, ) end

---@param guid number
---@return nil
function movutl.Project:RemoveComposition( guid, ) end

---@class SceneChangeEntt
---@field type_ number
---@field invert_ boolean
---@field blur_ number
movutl.SceneChangeEntt = {}
movutl.SceneChangeEntt.type_ = SceneChangeType_Fade
movutl.SceneChangeEntt.invert_ = false
movutl.SceneChangeEntt.blur_ = 0.0 f

---@param name string
---@return Ref<SceneChangeEntt>
function movutl.SceneChangeEntt:Create( name, ) end

---@return EntityType
function movutl.SceneChangeEntt:getType( ) end

---@param frame number
---@return number
function movutl.SceneChangeEntt:progress( frame, ) end

---@param scene_layer number
---@param layer_i number
---@return boolean
function movutl.SceneChangeEntt:affects( scene_layer, layer_i, ) end

---@class ShapeEntt
---@field size_ Vec2
---@field color_ Vec4b
---@field shape_type_ number
---@field custom_path string
---@field border_color_ Vec4b
---@field border_width_ number
movutl.ShapeEntt = {}
movutl.ShapeEntt.size_ = Vec2 ( 200 , 200 )
movutl.ShapeEntt.color_ = Vec4b ( 255 , 255 , 255 , 255 )
movutl.ShapeEntt.shape_type_ = ShapeType_Rect
movutl.ShapeEntt.custom_path = ""
movutl.ShapeEntt.border_color_ = Vec4b ( 0 , 0 , 0 , 255 )
movutl.ShapeEntt.border_width_ = 0

---@param name string
---@param type ShapeType
---@return Ref<ShapeEntt>
function movutl.ShapeEntt:Create( name, type, ) end

---@return EntityType
function movutl.ShapeEntt:getType( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.ShapeEntt:source_size( size, origin_offset, ) end

---@class TextEntt
---@field dirty_ number
---@field speed number
---@field font string
---@field text string
---@field separate boolean
---@field font_size_ number
---@field bold_ boolean
---@field italic_ boolean
---@field spacing_x_ number
---@field spacing_y_ number
---@field monospace_ boolean
---@field align_ number
---@field deco_ number
---@field color_ Vec4b
---@field deco_color_ Vec4b
movutl.TextEntt = {}
movutl.TextEntt.dirty_ = 0
movutl.TextEntt.speed = 100.0
movutl.TextEntt.font = ""
movutl.TextEntt.text = ""
movutl.TextEntt.separate = false
movutl.TextEntt.font_size_ = 34
movutl.TextEntt.bold_ = false
movutl.TextEntt.italic_ = false
movutl.TextEntt.spacing_x_ = 0
movutl.TextEntt.spacing_y_ = 0
movutl.TextEntt.monospace_ = false
movutl.TextEntt.align_ = TextAlign_CenterMiddle
movutl.TextEntt.deco_ = TextDeco_Plain
movutl.TextEntt.color_ = Vec4b ( 255 , 255 , 255 , 255 )
movutl.TextEntt.deco_color_ = Vec4b ( 0 , 0 , 0 , 255 )

---@return Vec2
function movutl.TextEntt:align_origin_offset( ) end

---@param text string
---@param font string
---@return Ref<TextEntt>
function movutl.TextEntt:Create( text, font, ) end

---@return EntityType
function movutl.TextEntt:getType( ) end

---@param size Vec2 
---@param origin_offset Vec2 
---@return boolean
function movutl.TextEntt:source_size( size, origin_offset, ) end

---@class TrackLayer
---@field active boolean
---@field entts table
movutl.TrackLayer = {}
movutl.TrackLayer.active = true
movutl.TrackLayer.entts = {}

---@param guid number
---@return Ref<Entity>
function movutl.TrackLayer:find_entt( guid, ) end

---@return string
function movutl.TrackLayer:str( ) end

---@return string
function movutl.TrackLayer:summary( ) end

---@class Workspace
---@field name string
---@field entries table
movutl.Workspace = {}
movutl.Workspace.name = ""
movutl.Workspace.entries = {}

---@param window_name string
---@param dir number
---@param ratio number
---@return Workspace 
function movutl.Workspace:add_entry( window_name, dir, ratio, ) end

---@param window_name string
---@param parent string
---@param dir number
---@param ratio number
---@return Workspace 
function movutl.Workspace:split_entry( window_name, parent, dir, ratio, ) end

---@return Workspace 
function movutl.Workspace:clear_entries( ) end

---@class WorkspaceEntry
---@field window_name string
---@field dir number
---@field ratio number
---@field parent string
movutl.WorkspaceEntry = {}
movutl.WorkspaceEntry.window_name = ""
movutl.WorkspaceEntry.dir = ImGuiDir_None
movutl.WorkspaceEntry.ratio = 0.5 f
movutl.WorkspaceEntry.parent = ""

---@param name std::string 
---@param type number
---@param invert bool 
---@return boolean
function movutl.SceneChangeFromExoName( name, type, invert, )end

---@param frame number
---@param fstart number
---@param fend number
---@return number
function movutl.SceneChangeProgress( frame, fstart, fend, )end

---@param type number
---@param p number
---@param nx number
---@param ny number
---@param invert boolean
---@param blur number
---@return number
function movutl.SceneChangeWeight( type, p, nx, ny, invert, blur, )end

---@param entt Ref<Entity> 
---@param filter_name string
---@return boolean
function movutl.add_filter_to_entity( entt, filter_name, )end

---@param entt Ref<Image> 
---@param filter_name string
---@return boolean
function movutl.add_filter_to_image( entt, filter_name, )end

---@param filter_name string
---@return boolean
function movutl.add_filter_to_selected_entt( filter_name, )end

---@param entt Ref<ShapeEntt> 
---@param filter_name string
---@return boolean
function movutl.add_filter_to_shape( entt, filter_name, )end

---@param name string
---@param path string
---@param start number
---@param layer number
---@return boolean
function movutl.add_new_audio_track( name, path, start, layer, )end

---@param script_name std::string 
---@param start number
---@param end number
---@return Ref<Entity>
function movutl.add_new_custom_object_track( script_name, start, end, )end

---@param name string
---@param path string
---@param start number
---@param end number
---@return Ref<Image>
function movutl.add_new_image_track( name, path, start, end, )end

---@param name string
---@param start number
---@param end number
---@param comp_guid number
---@param layer number
---@return Ref<CompoRefEntt>
function movutl.add_new_scene_track( name, start, end, comp_guid, layer, )end

---@param name string
---@param start number
---@param end number
---@param type ShapeType
---@return Ref<ShapeEntt>
function movutl.add_new_shape_track( name, start, end, type, )end

---@param name string
---@param start number
---@param end number
---@return Ref<TextEntt>
function movutl.add_new_text_track( name, start, end, )end

---@param name string
---@param type EntityType
---@param start number
---@param end number
---@return boolean
function movutl.add_new_track( name, type, start, end, )end

---@param name string
---@param path string
---@param start number
---@param layer number
---@return Ref<Entity>
function movutl.add_new_video_track( name, path, start, layer, )end

---@param name string
---@return nil
function movutl.apply_imgui_style( name, )end

---@param name string
---@return nil
function movutl.apply_workspace( name, )end

---@return Ref<Image>
function movutl.capture_screen( )end

---@return nil
function movutl.clear_selected_entts( )end

---@param time number
---@return nil
function movutl.cv_waitkey( time, )end

---@param src Ref<Entity> 
---@return Ref<Entity>
function movutl.duplicate_asset( src, )end

---@param path string
---@return boolean
function movutl.export_composition_video( path, )end

---@param path string
---@return boolean
function movutl.export_current_frame_png( path, )end

---@param path string
---@return boolean
function movutl.export_screen_png( path, )end

---@param path string
---@param type EntityType
---@return InputPluginTable 
function movutl.get_compatible_plugin( path, type, )end

---@param entt Ref<Entity> 
---@return ImU32
function movutl.get_entt_color( entt, )end

---@return table
function movutl.get_selected_entts( )end

---@param frame number
---@return nil
function movutl.goto_frame( frame, )end

---@return boolean
function movutl.has_project_path( )end

---@return boolean
function movutl.has_unsaved_project_paint( )end

---@param path string
---@return Ref<Entity>
function movutl.import_media_file( path, )end

---@return nil
function movutl.init( )end

---@return nil
function movutl.invalidate_changed_paint( )end

---@return boolean
function movutl.is_playing( )end

---@param shortcut std::string 
---@return boolean
function movutl.is_shortcut_held( shortcut, )end

---@return nil
function movutl.new_project( )end

---@param path string
---@return boolean
function movutl.open_file( path, )end

---@param path string
---@return boolean
function movutl.open_project( path, )end

---@return nil
function movutl.pause( )end

---@return nil
function movutl.play( )end

---@param name string
---@param style ImGuiStyle 
---@return nil
function movutl.register_imgui_style( name, style, )end

---@param name string
---@param workspace Workspace 
---@return nil
function movutl.register_workspace( name, workspace, )end

---@param name string
---@return nil
function movutl.remove_imgui_style( name, )end

---@param name string
---@return nil
function movutl.remove_workspace( name, )end

---@return nil
function movutl.render_main_menu_bar( )end

---@return nil
function movutl.render_status_bar( )end

---@return nil
function movutl.reset( )end

---@return nil
function movutl.reset_workspace( )end

---@param path string
---@return boolean
function movutl.run_lua_file( path, )end

---@return boolean
function movutl.save_project( )end

---@param path string
---@return boolean
function movutl.save_project_as( path, )end

---@param entt Ref<Entity> 
---@return nil
function movutl.select_entt( entt, )end

---@param index number
---@return boolean
function movutl.select_entt_by_index( index, )end

---@param entts table
---@return nil
function movutl.select_entts( entts, )end

---@param entt Ref<Image> 
---@param filter_name string
---@param param_name string
---@param value number
---@return boolean
function movutl.set_image_filter_param( entt, filter_name, param_name, value, )end

---@param entt Ref<ShapeEntt> 
---@param filter_name string
---@param param_name string
---@param value number
---@return boolean
function movutl.set_shape_filter_param( entt, filter_name, param_name, value, )end

---@param ctx std::string 
---@return nil
function movutl.set_shortcut_context( ctx, )end

---@return boolean
function movutl.should_terminate( )end

---@return nil
function movutl.terminate( )end

---@return nil
function movutl.update( )end

   return movutl