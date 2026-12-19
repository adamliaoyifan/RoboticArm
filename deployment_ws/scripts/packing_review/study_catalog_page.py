"""Public projection of a frozen study catalog. Filtering never changes solver rank."""
POSE_HEADINGS = {'WDH': (0, 180), 'DWH': (90, 270), 'WHD': (0, 180), 'HWD': (90, 270)}
PUBLIC_FIELDS = ('id', 'rank', 'heading', 'center', 'corners', 'coverage', 'margin_m', 'production_reason')


def index_catalog(catalog):
    """Index once when the verified summary is loaded, before serving any pages."""
    groups = {pose: [] for pose in POSE_HEADINGS}
    groups['ALL'] = []
    index = {}
    for row in catalog['items']:
        pose = row.get('pose_id')
        if pose is None and 'rejections' not in catalog:
            # Legacy catalogs predate side placement and contain upright headings only.
            pose = 'WDH' if row['heading'] in (0, 180) else 'DWH'
        if row['heading'] not in POSE_HEADINGS.get(pose, ()) or row['id'] in index:
            raise ValueError('INVALID_CATALOG')
        item = {field: row[field] for field in PUBLIC_FIELDS}
        item['pose_id'] = pose
        index[item['id']] = item
        groups[pose].append(item)
        groups['ALL'].append(item)
    best = catalog['recommended_id']
    if best is not None and index.get(best, {}).get('pose_id') not in ('WDH', 'DWH'):
        raise ValueError('INVALID_RECOMMENDATION')
    identity = {k: catalog[k] for k in ('session_id', 'version', 'catalog_id', 'recommended_id', 'status')}
    return dict(identity, index=index, legacy='rejections' not in catalog, groups=groups,
                rejections=catalog.get('rejections', {}),
                counts={pose: len(items) for pose, items in groups.items()})


def catalog_page(catalog, offset=0, pose_id='ALL', *, historical=False, planning_unavailable=''):
    if type(offset) is not int or offset < 0:
        raise ValueError('INVALID_OFFSET')
    if type(pose_id) is not str or pose_id not in catalog['groups']:
        raise ValueError('INVALID_POSE')
    items = catalog['groups'][pose_id]
    data = {k: catalog[k] for k in ('session_id', 'version', 'catalog_id', 'recommended_id',
                                    'status', 'counts', 'rejections')}
    return dict(data, pose_id=pose_id, offset=offset, total=len(items), items=items[offset:offset+25],
                recommended=catalog['index'].get(catalog['recommended_id']),
                historical=historical, planning_unavailable=planning_unavailable)
