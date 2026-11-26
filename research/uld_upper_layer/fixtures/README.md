# Upper-layer reference scene

`reference_scene.yaml` preserves the independent ideal-input scene used before
production retired `src/luggage_description/config/scene_tf.yaml`. Source:
`1482dc937d38962dd72bc1e7ef8cbff4aaff4bbc`, original SHA-256
`2521035e87d9ddb84eda0bdae46d4592abc5af4aba067ac233e3990c292bedb9`.

All geometry/pose values are unchanged. Only a research-only comment, the
relative catalogue path, and an explicit contact-model path were added. These
resources remain owned by luggage_description. This is the default for the
independent research fixture, never a deployment geometry authority or a
production launch fallback. For current-cell experiments pass
`--scene-config src/luggage_description/config/scene_tf_deploy_update.yaml`
to the scene generator (or an explicit `scene_path` to `assets.load`).

Do not change collision assertions or copy the current-cell transforms into
this fixture to make old test cases pass. A changed experimental scene needs
its own start configurations, fixtures, and evidence.
