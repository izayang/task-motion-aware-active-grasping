# Contact labels and assets

The [catalog](../data/contact_regions/catalog.json) lists the active objects. Each annotation assigns part IDs to mesh faces and maps a task to the part IDs it allows. Several parts can share a request. For example, the screwdriver's shaft and tip form a single permitted region.

| Asset | Contact definition |
| --- | --- |
| [Mug](../data/contact_regions/annotations/025_mug.json) | Handle or all remaining vessel surfaces. The current body request merges the earlier wall variants. |
| [Screwdriver](../data/contact_regions/annotations/043_phillips_screwdriver.json) | Handle or the metal shaft and tip. |
| [Wooden spoon](../data/contact_regions/annotations/polyhaven_wooden_spoon.json) | Bowl or handle. The transition belongs to the handle. |
| [Mustard bottle](../data/contact_regions/annotations/006_mustard_bottle.json) | Cap and nozzle or bottle body. |
| [Marker](../data/contact_regions/candidates/040_large_marker/README.md) | Cap or barrel. The seam follows the scan's color boundary. |

![Two labeled regions of the wooden spoon](../results/development/execution_repair_20261118/spoon_two_parts_overview.png)

## Inspect a boundary

Start the [local viewer](../README.md#explore-the-contact-regions). Select **All parts** to see separate labels, then **Contact region** to see which labels a task permits together. Drag to rotate, scroll to zoom or click a face. The viewer uses reduced geometry for inspection. The offline audit uses the recorded contacts and full annotation mesh.

## Data flow

- [Raw models](../data/contact_regions/raw/) retain their source units and textures. The [simulation assets](../data/contact_regions/simulation/) provide visual geometry, collision shapes and URDFs.
- [Annotation metadata and arrays](../data/contact_regions/annotations/) store the region rules and face IDs. Preserve face ordering when rebuilding.
- [Asset preparation](../tools/assets/) contains the downloaders, spoon conversion, face labeling and viewer builder. The labeling script writes `review/meshes.json` locally. The builder embeds the selected models into [the standalone page](../data/contact_regions/review/index.html). Regeneration changes tracked data, so use it when revising labels.
- The [benchmark copies](../benchmarks/occlusion/annotations/) are fixed inputs for recorded suites. Changing the catalog alone does not redefine a published task. Register a new revision when changing benchmark labels.

The YCB spoon, hammer and spatula remain as historical assets. The current spoon comes from Poly Haven. Read the [attribution notes](../THIRD_PARTY.md) for source terms.
